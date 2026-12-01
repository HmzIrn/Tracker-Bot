import 'dart:async';
import 'dart:convert';
import 'dart:math';
import 'dart:typed_data';
import 'dart:ui' as ui;

import 'package:flutter/material.dart';
import 'package:web_socket_channel/web_socket_channel.dart';

void main() {
  runApp(const SurveillanceApp());
}

class SurveillanceApp extends StatelessWidget {
  const SurveillanceApp({super.key});

  @override
  Widget build(BuildContext context) {
    return MaterialApp(
      title: 'Surveillance Tracker Bot',
      debugShowCheckedModeBanner: false,
      theme: ThemeData.dark(useMaterial3: true).copyWith(
        colorScheme: ColorScheme.fromSeed(
          seedColor: const Color(0xFF00C2A8),
          brightness: Brightness.dark,
        ),
      ),
      home: const DashboardPage(),
    );
  }
}

enum MapToolMode { sendGoal, setInitialPose }

class DashboardPage extends StatefulWidget {
  const DashboardPage({super.key});

  @override
  State<DashboardPage> createState() => _DashboardPageState();
}

class _DashboardPageState extends State<DashboardPage> {
  final TextEditingController _urlCtrl =
      TextEditingController(text: 'ws://localhost:9090');
  final TextEditingController _goalXCtrl = TextEditingController(text: '0.0');
  final TextEditingController _goalYCtrl = TextEditingController(text: '0.0');

  WebSocketChannel? _channel;
  StreamSubscription? _wsSub;
  bool _connected = false;
  String _wsStatus = 'Disconnected';

  // State machine & telemetry
  String _orchestratorState = 'idle';
  String _localizationState = 'unknown';
  bool _localizationReady = false;
  String _localizationError = '';
  String _explorationStatus = 'idle';
  String _navStatus = 'idle';
  String _personActivity = 'None';

  // Live OccupancyGrid
  ui.Image? _mapImage;
  int _mapWidth = 0;
  int _mapHeight = 0;
  double _mapRes = 0.05;
  double _mapOriginX = -8.5;
  double _mapOriginY = -8.5;
  bool _decodingMap = false;

  // Pose, scan, paths
  double _robotX = 6.2;
  double _robotY = 6.0;
  double _robotYaw = 0.0;
  String _poseSource = 'none';
  DateTime? _lastAmclTime;
  final List<Offset> _trail = [];
  List<Offset> _scanWorldPts = [];
  List<Offset> _plannedPath = [];
  List<Offset> _smoothedPath = [];
  Offset? _goalPoint;
  MapToolMode _toolMode = MapToolMode.sendGoal;

  // Live camera JPEGs
  Uint8List? _overheadJpeg;
  Uint8List? _cornerJpeg;
  Uint8List? _tb3Jpeg;

  @override
  void initState() {
    super.initState();
    _connect();
  }

  @override
  void dispose() {
    _wsSub?.cancel();
    _channel?.sink.close();
    _urlCtrl.dispose();
    _goalXCtrl.dispose();
    _goalYCtrl.dispose();
    super.dispose();
  }

  bool get _canDispatchGoals {
    final freshAmcl = _lastAmclTime != null &&
        DateTime.now().difference(_lastAmclTime!).inSeconds <= 3;
    return (_localizationReady && freshAmcl) ||
        _localizationState == 'mapping' ||
        _orchestratorState == 'mapping';
  }

  void _connect() {
    _wsSub?.cancel();
    _channel?.sink.close();
    final url = _urlCtrl.text.trim();
    try {
      final ch = WebSocketChannel.connect(Uri.parse(url));
      setState(() {
        _channel = ch;
        _connected = true;
        _wsStatus = 'Connected ($url)';
      });
      _subscribeAll();
      _wsSub = ch.stream.listen(
        _onWsMessage,
        onError: (e) => setState(() {
          _connected = false;
          _wsStatus = 'Error: $e';
        }),
        onDone: () => setState(() {
          _connected = false;
          _wsStatus = 'Disconnected';
        }),
      );
    } catch (e) {
      setState(() {
        _connected = false;
        _wsStatus = 'Connect failed: $e';
      });
    }
  }

  void _sendJson(Map<String, dynamic> payload) {
    if (_channel == null || !_connected) return;
    _channel!.sink.add(jsonEncode(payload));
  }

  void _subscribe(String topic, String type, {int throttleMs = 0}) {
    final msg = <String, dynamic>{
      'op': 'subscribe',
      'topic': topic,
      'type': type,
    };
    if (throttleMs > 0) msg['throttle_rate'] = throttleMs;
    _sendJson(msg);
  }

  void _subscribeAll() {
    _subscribe('/map', 'nav_msgs/msg/OccupancyGrid', throttleMs: 800);
    _subscribe('/amcl_pose', 'geometry_msgs/msg/PoseWithCovarianceStamped',
        throttleMs: 150);
    _subscribe('/odom', 'nav_msgs/msg/Odometry', throttleMs: 200);
    _subscribe('/scan', 'sensor_msgs/msg/LaserScan', throttleMs: 250);
    _subscribe('/planned_path', 'nav_msgs/msg/Path');
    _subscribe('/smoothed_path', 'nav_msgs/msg/Path');
    _subscribe('/goal_pose', 'geometry_msgs/msg/PoseStamped');
    _subscribe('/orchestrator_state', 'std_msgs/msg/String');
    _subscribe('/localization_state', 'std_msgs/msg/String');
    _subscribe('/localization_ready', 'std_msgs/msg/Bool');
    _subscribe('/localization_error', 'std_msgs/msg/String');
    _subscribe('/exploration_status', 'std_msgs/msg/String');
    _subscribe('/nav_status', 'std_msgs/msg/String');
    _subscribe('/person_activity', 'std_msgs/msg/String');
    _subscribe('/yolo/annotated/compressed', 'sensor_msgs/msg/CompressedImage',
        throttleMs: 250);
    _subscribe(
        '/yolo/corner/annotated/compressed', 'sensor_msgs/msg/CompressedImage',
        throttleMs: 250);
    _subscribe('/tb3_camera/image_raw/compressed',
        'sensor_msgs/msg/CompressedImage',
        throttleMs: 250);
  }

  void _onWsMessage(dynamic raw) {
    if (raw is! String) return;
    final Map<String, dynamic> pkt;
    try {
      pkt = jsonDecode(raw) as Map<String, dynamic>;
    } catch (_) {
      return;
    }
    if (pkt['op'] != 'publish') return;
    final topic = pkt['topic'] as String?;
    final msg = pkt['msg'] as Map<String, dynamic>?;
    if (topic == null || msg == null) return;

    switch (topic) {
      case '/map':
        _decodeMap(msg);
        break;
      case '/amcl_pose':
        _handlePose(msg['pose']?['pose'], isAmcl: true);
        break;
      case '/odom':
        final stale = _lastAmclTime == null ||
            DateTime.now().difference(_lastAmclTime!).inSeconds > 3;
        if (stale) _handlePose(msg['pose']?['pose'], isAmcl: false);
        break;
      case '/scan':
        _handleScan(msg);
        break;
      case '/planned_path':
        setState(() => _plannedPath = _parsePath(msg));
        break;
      case '/smoothed_path':
        setState(() => _smoothedPath = _parsePath(msg));
        break;
      case '/goal_pose':
        final p = msg['pose']?['position'];
        if (p != null) {
          setState(() {
            _goalPoint = Offset(
              (p['x'] as num).toDouble(),
              (p['y'] as num).toDouble(),
            );
          });
        }
        break;
      case '/orchestrator_state':
        setState(() => _orchestratorState = (msg['data'] ?? '').toString());
        break;
      case '/localization_state':
        setState(() => _localizationState = (msg['data'] ?? '').toString());
        break;
      case '/localization_ready':
        setState(() => _localizationReady = msg['data'] == true);
        break;
      case '/localization_error':
        setState(() => _localizationError = (msg['data'] ?? '').toString());
        break;
      case '/exploration_status':
        setState(() => _explorationStatus = (msg['data'] ?? '').toString());
        break;
      case '/nav_status':
        setState(() => _navStatus = (msg['data'] ?? '').toString());
        break;
      case '/person_activity':
        setState(() => _personActivity = (msg['data'] ?? 'None').toString());
        break;
      case '/yolo/annotated/compressed':
        final b = _decodeB64(msg['data']);
        if (b != null) setState(() => _overheadJpeg = b);
        break;
      case '/yolo/corner/annotated/compressed':
        final b = _decodeB64(msg['data']);
        if (b != null) setState(() => _cornerJpeg = b);
        break;
      case '/tb3_camera/image_raw/compressed':
        final b = _decodeB64(msg['data']);
        if (b != null) setState(() => _tb3Jpeg = b);
        break;
    }
  }

  Uint8List? _decodeB64(dynamic data) {
    if (data is! String || data.isEmpty) return null;
    try {
      return base64Decode(data);
    } catch (_) {
      return null;
    }
  }

  void _handlePose(Map<String, dynamic>? pose, {required bool isAmcl}) {
    if (pose == null) return;
    final pos = pose['position'];
    final ori = pose['orientation'];
    if (pos == null || ori == null) return;
    final x = (pos['x'] as num).toDouble();
    final y = (pos['y'] as num).toDouble();
    final z = (ori['z'] as num).toDouble();
    final w = (ori['w'] as num).toDouble();
    final yaw = atan2(2.0 * w * z, 1.0 - 2.0 * z * z);

    setState(() {
      _robotX = x;
      _robotY = y;
      _robotYaw = yaw;
      if (isAmcl) {
        _lastAmclTime = DateTime.now();
        _poseSource = 'AMCL';
      } else {
        _poseSource = _localizationState == 'mapping' ? 'SLAM/Odom' : 'Odom (no AMCL)';
      }
      if (_trail.isEmpty ||
          (_trail.last - Offset(x, y)).distance > 0.08) {
        _trail.add(Offset(x, y));
        if (_trail.length > 400) _trail.removeAt(0);
      }
    });
  }

  void _handleScan(Map<String, dynamic> msg) {
    final ranges = msg['ranges'] as List<dynamic>?;
    if (ranges == null) return;
    final aMin = (msg['angle_min'] as num?)?.toDouble() ?? 0.0;
    final aInc = (msg['angle_increment'] as num?)?.toDouble() ?? 0.0;
    final rMin = (msg['range_min'] as num?)?.toDouble() ?? 0.1;
    final rMax = (msg['range_max'] as num?)?.toDouble() ?? 12.0;

    final pts = <Offset>[];
    for (int i = 0; i < ranges.length; i += 2) {
      final r = (ranges[i] as num?)?.toDouble();
      if (r == null || !r.isFinite || r <= rMin || r >= rMax) continue;
      final a = _robotYaw + aMin + i * aInc;
      pts.add(Offset(_robotX + r * cos(a), _robotY + r * sin(a)));
    }
    setState(() => _scanWorldPts = pts);
  }

  List<Offset> _parsePath(Map<String, dynamic> msg) {
    final poses = msg['poses'] as List<dynamic>? ?? const [];
    final out = <Offset>[];
    for (final item in poses) {
      final p = item?['pose']?['position'];
      if (p != null) {
        out.add(Offset((p['x'] as num).toDouble(), (p['y'] as num).toDouble()));
      }
    }
    return out;
  }

  Future<void> _decodeMap(Map<String, dynamic> msg) async {
    if (_decodingMap) return;
    _decodingMap = true;
    try {
      final info = msg['info'] as Map<String, dynamic>;
      final w = (info['width'] as num).toInt();
      final h = (info['height'] as num).toInt();
      final res = (info['resolution'] as num).toDouble();
      final ox = (info['origin']['position']['x'] as num).toDouble();
      final oy = (info['origin']['position']['y'] as num).toDouble();
      final data = msg['data'] as List<dynamic>;
      if (w <= 0 || h <= 0 || data.length < w * h) return;

      final rgba = Uint8List(w * h * 4);
      for (int row = 0; row < h; row++) {
        // Flip Y so row 0 (bottom in ROS map) is bottom in UI image
        final srcRow = h - 1 - row;
        for (int col = 0; col < w; col++) {
          final val = (data[srcRow * w + col] as num).toInt();
          final idx = (row * w + col) * 4;
          if (val < 0) {
            rgba[idx] = 55;
            rgba[idx + 1] = 65;
            rgba[idx + 2] = 75;
            rgba[idx + 3] = 255;
          } else if (val >= 50) {
            rgba[idx] = 15;
            rgba[idx + 1] = 20;
            rgba[idx + 2] = 25;
            rgba[idx + 3] = 255;
          } else {
            rgba[idx] = 228;
            rgba[idx + 1] = 234;
            rgba[idx + 2] = 238;
            rgba[idx + 3] = 255;
          }
        }
      }

      final completer = Completer<ui.Image>();
      ui.decodeImageFromPixels(
        rgba,
        w,
        h,
        ui.PixelFormat.rgba8888,
        completer.complete,
      );
      final img = await completer.future;
      if (!mounted) return;
      setState(() {
        _mapImage = img;
        _mapWidth = w;
        _mapHeight = h;
        _mapRes = res;
        _mapOriginX = ox;
        _mapOriginY = oy;
      });
    } finally {
      _decodingMap = false;
    }
  }

  void _publishString(String topic, String data) {
    _sendJson({
      'op': 'publish',
      'topic': topic,
      'msg': {'data': data},
    });
  }

  void _publishGoal(double x, double y) {
    if (!_canDispatchGoals) {
      ScaffoldMessenger.of(context).showSnackBar(
        const SnackBar(
          content: Text('Goal blocked: waiting for fresh AMCL or active SLAM.'),
        ),
      );
      return;
    }
    final nowMs = DateTime.now().millisecondsSinceEpoch;
    _sendJson({
      'op': 'publish',
      'topic': '/goal_pose',
      'msg': {
        'header': {
          'stamp': {'sec': nowMs ~/ 1000, 'nanosec': (nowMs % 1000) * 1000000},
          'frame_id': 'map',
        },
        'pose': {
          'position': {'x': x, 'y': y, 'z': 0.0},
          'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0},
        },
      },
    });
    setState(() {
      _goalPoint = Offset(x, y);
      _goalXCtrl.text = x.toStringAsFixed(2);
      _goalYCtrl.text = y.toStringAsFixed(2);
    });
  }

  void _publishInitialPose(double x, double y) {
    final nowMs = DateTime.now().millisecondsSinceEpoch;
    final cov = List<double>.filled(36, 0.0);
    cov[0] = 0.25;
    cov[7] = 0.25;
    cov[35] = 0.0685;
    _sendJson({
      'op': 'publish',
      'topic': '/initialpose',
      'msg': {
        'header': {
          'stamp': {'sec': nowMs ~/ 1000, 'nanosec': (nowMs % 1000) * 1000000},
          'frame_id': 'map',
        },
        'pose': {
          'pose': {
            'position': {'x': x, 'y': y, 'z': 0.0},
            'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0},
          },
          'covariance': cov,
        },
      },
    });
  }

  @override
  Widget build(BuildContext context) {
    return Scaffold(
      appBar: AppBar(
        title: const Text('Surveillance Tracker Bot — Control & Auto-Mapping'),
        actions: [
          SizedBox(
            width: 210,
            child: TextField(
              controller: _urlCtrl,
              decoration: const InputDecoration(
                isDense: true,
                border: OutlineInputBorder(),
                labelText: 'ROSBridge WS',
              ),
            ),
          ),
          const SizedBox(width: 8),
          FilledButton.icon(
            onPressed: _connect,
            icon: Icon(_connected ? Icons.link : Icons.link_off),
            label: Text(_connected ? 'Connected' : 'Connect'),
          ),
          const SizedBox(width: 12),
        ],
      ),
      body: Column(
        children: [
          _buildControlBar(),
          if (_localizationError.isNotEmpty && !_localizationReady)
            Container(
              width: double.infinity,
              color: Colors.red.shade900.withValues(alpha: 0.7),
              padding: const EdgeInsets.symmetric(horizontal: 12, vertical: 6),
              child: Text('Status Alert: $_localizationError',
                  style: const TextStyle(fontWeight: FontWeight.w600)),
            ),
          Expanded(
            child: Row(
              children: [
                Expanded(flex: 3, child: _buildMapPanel()),
                const VerticalDivider(width: 1),
                Expanded(flex: 2, child: _buildCamerasPanel()),
              ],
            ),
          ),
        ],
      ),
    );
  }

  Widget _buildControlBar() {
    return Container(
      padding: const EdgeInsets.all(10),
      color: const Color(0xFF161B22),
      child: Wrap(
        spacing: 8,
        runSpacing: 8,
        crossAxisAlignment: WrapCrossAlignment.center,
        children: [
          _chip('WS', _wsStatus, _connected ? Colors.teal : Colors.red),
          _chip('Orchestrator', _orchestratorState, Colors.blueGrey),
          _chip(
            'Localization',
            '$_localizationState (${_localizationReady ? "READY" : "NOT READY"})',
            _localizationReady ? Colors.green : Colors.orange,
          ),
          _chip('Pose', _poseSource,
              _poseSource == 'AMCL' ? Colors.green : Colors.amber),
          _chip('Explorer', _explorationStatus, Colors.indigo),
          _chip('Nav', _navStatus, Colors.cyan),
          _chip('Human', _personActivity,
              _personActivity == 'Staying' ? Colors.redAccent : Colors.teal),
          const SizedBox(width: 12),
          FilledButton.tonalIcon(
            onPressed: () => _publishString('/orchestrator_cmd', 'remap'),
            icon: const Icon(Icons.explore),
            label: const Text('Start Auto-Map (SLAM)'),
          ),
          FilledButton.tonalIcon(
            onPressed: () =>
                _publishString('/orchestrator_cmd', 'save_and_switch'),
            icon: const Icon(Icons.save),
            label: const Text('Save Map & Switch to AMCL'),
          ),
          OutlinedButton(
            onPressed: () => _publishString(
              '/exploration_cmd',
              _explorationStatus == 'paused' ? 'resume' : 'pause',
            ),
            child: Text(_explorationStatus == 'paused' ? 'Resume' : 'Pause'),
          ),
          FilledButton(
            style: FilledButton.styleFrom(backgroundColor: Colors.red.shade700),
            onPressed: () {
              _publishString('/orchestrator_cmd', 'stop');
              _sendJson({
                'op': 'publish',
                'topic': '/stop_robot',
                'msg': {'data': true},
              });
            },
            child: const Text('STOP'),
          ),
        ],
      ),
    );
  }

  Widget _chip(String label, String val, Color color) {
    return Chip(
      backgroundColor: color.withValues(alpha: 0.22),
      side: BorderSide(color: color.withValues(alpha: 0.6)),
      label: Text('$label: $val', style: const TextStyle(fontSize: 12)),
    );
  }

  Widget _buildMapPanel() {
    return Column(
      children: [
        Padding(
          padding: const EdgeInsets.all(8),
          child: Wrap(
            spacing: 8,
            runSpacing: 8,
            crossAxisAlignment: WrapCrossAlignment.center,
            children: [
              SegmentedButton<MapToolMode>(
                segments: const [
                  ButtonSegment(
                      value: MapToolMode.sendGoal, label: Text('Tap: Goal')),
                  ButtonSegment(
                      value: MapToolMode.setInitialPose,
                      label: Text('Tap: Set Start Pose')),
                ],
                selected: {_toolMode},
                onSelectionChanged: (s) => setState(() => _toolMode = s.first),
              ),
              SizedBox(
                width: 75,
                child: TextField(
                  controller: _goalXCtrl,
                  decoration: const InputDecoration(
                      isDense: true, labelText: 'X (m)', border: OutlineInputBorder()),
                ),
              ),
              SizedBox(
                width: 75,
                child: TextField(
                  controller: _goalYCtrl,
                  decoration: const InputDecoration(
                      isDense: true, labelText: 'Y (m)', border: OutlineInputBorder()),
                ),
              ),
              FilledButton(
                onPressed: _canDispatchGoals
                    ? () {
                        final x = double.tryParse(_goalXCtrl.text) ?? 0.0;
                        final y = double.tryParse(_goalYCtrl.text) ?? 0.0;
                        _publishGoal(x, y);
                      }
                    : null,
                child: const Text('Go'),
              ),
            ],
          ),
        ),
        Expanded(
          child: LayoutBuilder(
            builder: (context, constraints) {
              return GestureDetector(
                onTapUp: (details) {
                  if (_mapWidth <= 0 || _mapHeight <= 0) return;
                  final wx = _mapOriginX +
                      (details.localPosition.dx / constraints.maxWidth) *
                          (_mapWidth * _mapRes);
                  final wy = _mapOriginY +
                      (1.0 - details.localPosition.dy / constraints.maxHeight) *
                          (_mapHeight * _mapRes);
                  if (_toolMode == MapToolMode.sendGoal) {
                    _publishGoal(wx, wy);
                  } else {
                    _publishInitialPose(wx, wy);
                  }
                },
                child: Container(
                  color: const Color(0xFF0D1117),
                  width: double.infinity,
                  height: double.infinity,
                  child: CustomPaint(
                    painter: _MapPainter(
                      mapImage: _mapImage,
                      mapWidth: _mapWidth,
                      mapHeight: _mapHeight,
                      mapRes: _mapRes,
                      originX: _mapOriginX,
                      originY: _mapOriginY,
                      robotX: _robotX,
                      robotY: _robotY,
                      robotYaw: _robotYaw,
                      trail: _trail,
                      scanPts: _scanWorldPts,
                      plannedPath: _plannedPath,
                      smoothedPath: _smoothedPath,
                      goalPoint: _goalPoint,
                    ),
                  ),
                ),
              );
            },
          ),
        ),
      ],
    );
  }

  Widget _buildCamerasPanel() {
    return ListView(
      padding: const EdgeInsets.all(8),
      children: [
        _cameraCard('Overhead / Upper View', _overheadJpeg),
        const SizedBox(height: 8),
        _cameraCard('Corner / Main Room View', _cornerJpeg),
        const SizedBox(height: 8),
        _cameraCard('TurtleBot3 Onboard Live', _tb3Jpeg),
      ],
    );
  }

  Widget _cameraCard(String title, Uint8List? jpeg) {
    return Card(
      child: Padding(
        padding: const EdgeInsets.all(8),
        child: Column(
          crossAxisAlignment: CrossAxisAlignment.start,
          children: [
            Text(title, style: const TextStyle(fontWeight: FontWeight.bold)),
            const SizedBox(height: 6),
            AspectRatio(
              aspectRatio: 4 / 3,
              child: Container(
                color: Colors.black,
                alignment: Alignment.center,
                child: jpeg != null
                    ? Image.memory(jpeg, fit: BoxFit.contain, gaplessPlayback: true)
                    : const Text('Waiting for stream...',
                        style: TextStyle(color: Colors.white54)),
              ),
            ),
          ],
        ),
      ),
    );
  }
}

class _MapPainter extends CustomPainter {
  _MapPainter({
    required this.mapImage,
    required this.mapWidth,
    required this.mapHeight,
    required this.mapRes,
    required this.originX,
    required this.originY,
    required this.robotX,
    required this.robotY,
    required this.robotYaw,
    required this.trail,
    required this.scanPts,
    required this.plannedPath,
    required this.smoothedPath,
    required this.goalPoint,
  });

  final ui.Image? mapImage;
  final int mapWidth;
  final int mapHeight;
  final double mapRes;
  final double originX;
  final double originY;
  final double robotX;
  final double robotY;
  final double robotYaw;
  final List<Offset> trail;
  final List<Offset> scanPts;
  final List<Offset> plannedPath;
  final List<Offset> smoothedPath;
  final Offset? goalPoint;

  Offset _toCanvas(Offset w, Size size) {
    final mw = max(1e-3, mapWidth * mapRes);
    final mh = max(1e-3, mapHeight * mapRes);
    final nx = (w.dx - originX) / mw;
    final ny = 1.0 - (w.dy - originY) / mh;
    return Offset(nx * size.width, ny * size.height);
  }

  @override
  void paint(Canvas canvas, Size size) {
    if (mapImage != null && mapWidth > 0 && mapHeight > 0) {
      paintImage(
        canvas: canvas,
        rect: Offset.zero & size,
        image: mapImage!,
        fit: BoxFit.fill,
        filterQuality: FilterQuality.none,
      );
    }

    if (mapWidth <= 0 || mapHeight <= 0) return;

    // Trail
    if (trail.length > 1) {
      final p = Path()..moveTo(_toCanvas(trail.first, size).dx, _toCanvas(trail.first, size).dy);
      for (final pt in trail.skip(1)) {
        final c = _toCanvas(pt, size);
        p.lineTo(c.dx, c.dy);
      }
      canvas.drawPath(
        p,
        Paint()
          ..color = Colors.white54
          ..style = PaintingStyle.stroke
          ..strokeWidth = 1.5,
      );
    }

    // Planned path (cyan)
    _drawPath(canvas, size, plannedPath, Colors.cyanAccent, 2.2);
    // Smoothed path (green)
    _drawPath(canvas, size, smoothedPath, Colors.greenAccent, 3.0);

    // LaserScan points
    final scanPaint = Paint()..color = Colors.redAccent;
    for (final pt in scanPts) {
      canvas.drawCircle(_toCanvas(pt, size), 2.0, scanPaint);
    }

    // Goal marker
    if (goalPoint != null) {
      final gc = _toCanvas(goalPoint!, size);
      canvas.drawCircle(gc, 7, Paint()..color = Colors.amberAccent);
    }

    // Robot pose + heading arrow
    final rc = _toCanvas(Offset(robotX, robotY), size);
    canvas.drawCircle(rc, 7, Paint()..color = const Color(0xFF00C2A8));
    final tip = Offset(rc.dx + 14 * cos(-robotYaw), rc.dy + 14 * sin(-robotYaw));
    canvas.drawLine(
      rc,
      tip,
      Paint()
        ..color = Colors.white
        ..strokeWidth = 2.5,
    );
  }

  void _drawPath(Canvas canvas, Size size, List<Offset> pts, Color color, double w) {
    if (pts.length < 2) return;
    final p = Path();
    final first = _toCanvas(pts.first, size);
    p.moveTo(first.dx, first.dy);
    for (final pt in pts.skip(1)) {
      final c = _toCanvas(pt, size);
      p.lineTo(c.dx, c.dy);
    }
    canvas.drawPath(
      p,
      Paint()
        ..color = color
        ..style = PaintingStyle.stroke
        ..strokeWidth = w,
    );
  }

  @override
  bool shouldRepaint(covariant _MapPainter oldDelegate) => true;
}
