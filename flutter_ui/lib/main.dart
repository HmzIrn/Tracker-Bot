import 'dart:async';
import 'dart:convert';
import 'dart:math';
import 'dart:typed_data';
import 'dart:ui' as ui;

import 'package:flutter/material.dart';
import 'package:web_socket_channel/web_socket_channel.dart';

import 'wsl_launcher.dart';

void main() {
  runApp(const SurveillanceApp());
}

class SurveillanceApp extends StatelessWidget {
  const SurveillanceApp({super.key});

  @override
  Widget build(BuildContext context) {
    return MaterialApp(
      title: 'Surveillance Robot Dashboard',
      debugShowCheckedModeBanner: false,
      theme: ThemeData.dark(useMaterial3: true).copyWith(
        scaffoldBackgroundColor: const Color(0xFF0D1117),
        colorScheme: ColorScheme.fromSeed(
          seedColor: const Color(0xFF00C2A8),
          brightness: Brightness.dark,
        ),
      ),
      home: const DashboardPage(),
    );
  }
}

enum MapToolMode { pan, sendGoal, setInitialPose }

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
  int _tabIndex = 3; // Map tab default, matching EXE

  // State machine & telemetry
  String _orchestratorState = 'idle';
  String _localizationState = 'unknown';
  bool _localizationReady = false;
  String _localizationError = '';
  String _explorationStatus = 'idle';
  String _navStatus = 'idle';
  String _personActivity = 'None';
  final List<String> _activityLog = [];
  final WslLauncher _wsl = WslLauncher();
  String _wslLog = '';

  // Live OccupancyGrid
  ui.Image? _mapImage;
  int _mapWidth = 0;
  int _mapHeight = 0;
  double _mapRes = 0.05;
  double _mapOriginX = -8.5;
  double _mapOriginY = -8.5;
  bool _decodingMap = false;

  // Pose, odom, scan, paths
  double _robotX = 6.2;
  double _robotY = 6.0;
  double _robotYaw = 0.0;
  double _measLin = 0.0;
  double _measAng = 0.0;
  double _cmdLin = 0.0;
  double _cmdAng = 0.0;
  double _teleopLin = 0.20;
  double _teleopAng = 0.80;
  String _poseSource = 'none';
  DateTime? _lastAmclTime;
  final List<Offset> _trail = [];
  List<Offset> _scanWorldPts = [];
  List<Offset> _plannedPath = [];
  List<Offset> _smoothedPath = [];
  Offset? _goalPoint;
  MapToolMode _toolMode = MapToolMode.sendGoal;

  // Live camera JPEGs
  Uint8List? _overheadRawJpeg;
  Uint8List? _cornerRawJpeg;
  Uint8List? _yoloOverheadJpeg;
  Uint8List? _yoloCornerJpeg;
  Uint8List? _tb3Jpeg;

  @override
  void initState() {
    super.initState();
    _connect();
  }

  @override
  void dispose() {
    if (_wsl.isRunning) {
      _wsl.stopAll();
    }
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
        _wsStatus = 'ROS connected';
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
        _wsStatus = 'Connect failed';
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
    _subscribe('/odom', 'nav_msgs/msg/Odometry', throttleMs: 150);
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
    _subscribe('/surveillance_camera/image_raw/compressed',
        'sensor_msgs/msg/CompressedImage',
        throttleMs: 250);
    _subscribe('/corner_camera/image_raw/compressed',
        'sensor_msgs/msg/CompressedImage',
        throttleMs: 250);
    _subscribe('/yolo/annotated/compressed', 'sensor_msgs/msg/CompressedImage',
        throttleMs: 250);
    _subscribe(
        '/yolo/corner/annotated/compressed', 'sensor_msgs/msg/CompressedImage',
        throttleMs: 250);
    _subscribe('/tb3_camera/image_raw/compressed',
        'sensor_msgs/msg/CompressedImage',
        throttleMs: 200);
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
        final twist = msg['twist']?['twist'];
        if (twist != null) {
          _measLin = (twist['linear']?['x'] as num?)?.toDouble() ?? 0.0;
          _measAng = (twist['angular']?['z'] as num?)?.toDouble() ?? 0.0;
        }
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
        final act = (msg['data'] ?? 'None').toString();
        setState(() {
          _personActivity = act;
          final ts = DateTime.now().toIso8601String().substring(11, 19);
          _activityLog.insert(0, '[$ts] $act');
          if (_activityLog.length > 50) _activityLog.removeLast();
        });
        break;
      case '/surveillance_camera/image_raw/compressed':
        final b = _decodeB64(msg['data']);
        if (b != null) setState(() => _overheadRawJpeg = b);
        break;
      case '/corner_camera/image_raw/compressed':
        final b = _decodeB64(msg['data']);
        if (b != null) setState(() => _cornerRawJpeg = b);
        break;
      case '/yolo/annotated/compressed':
        final b = _decodeB64(msg['data']);
        if (b != null) setState(() => _yoloOverheadJpeg = b);
        break;
      case '/yolo/corner/annotated/compressed':
        final b = _decodeB64(msg['data']);
        if (b != null) setState(() => _yoloCornerJpeg = b);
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
        _poseSource =
            _localizationState == 'mapping' ? 'SLAM/Odom' : 'Odom (no AMCL)';
      }
      if (_trail.isEmpty || (_trail.last - Offset(x, y)).distance > 0.08) {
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

  void _publishCmdVel(double lin, double ang) {
    setState(() {
      _cmdLin = lin;
      _cmdAng = ang;
    });
    _sendJson({
      'op': 'publish',
      'topic': '/cmd_vel',
      'msg': {
        'linear': {'x': lin, 'y': 0.0, 'z': 0.0},
        'angular': {'x': 0.0, 'y': 0.0, 'z': ang},
      },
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
    const tabs = [
      (Icons.terminal, 'Launcher'),
      (Icons.videocam, 'Camera'),
      (Icons.person_search, 'YOLO'),
      (Icons.map, 'Map'),
      (Icons.list_alt, 'Activity'),
      (Icons.monitor_heart, 'Status'),
      (Icons.control_camera, 'Drive'),
    ];

    return Scaffold(
      body: Column(
        children: [
          // Top Header matching EXE
          Container(
            padding: const EdgeInsets.symmetric(horizontal: 16, vertical: 10),
            color: const Color(0xFF161B22),
            child: Row(
              children: [
                const Text(
                  'ROS2 Control',
                  style: TextStyle(fontSize: 20, fontWeight: FontWeight.w600),
                ),
                const Spacer(),
                SizedBox(
                  width: 200,
                  child: TextField(
                    controller: _urlCtrl,
                    style: const TextStyle(fontSize: 12),
                    decoration: const InputDecoration(
                      isDense: true,
                      border: OutlineInputBorder(),
                      contentPadding:
                          EdgeInsets.symmetric(horizontal: 8, vertical: 8),
                    ),
                  ),
                ),
                const SizedBox(width: 8),
                IconButton(
                  tooltip: 'Reconnect ROSBridge',
                  onPressed: _connect,
                  icon: const Icon(Icons.refresh),
                ),
                const SizedBox(width: 6),
                Icon(Icons.circle,
                    size: 10, color: _connected ? Colors.greenAccent : Colors.red),
                const SizedBox(width: 6),
                Text(_wsStatus, style: const TextStyle(fontSize: 13)),
              ],
            ),
          ),
          // 7-Tab Subbar matching EXE
          Container(
            padding: const EdgeInsets.symmetric(horizontal: 16, vertical: 6),
            color: const Color(0xFF11161D),
            child: SingleChildScrollView(
              scrollDirection: Axis.horizontal,
              child: Row(
                children: List.generate(tabs.length, (i) {
                  final active = _tabIndex == i;
                  return InkWell(
                    onTap: () => setState(() => _tabIndex = i),
                    child: Container(
                      padding: const EdgeInsets.symmetric(
                          horizontal: 16, vertical: 8),
                      decoration: BoxDecoration(
                        border: Border(
                          bottom: BorderSide(
                            color: active
                                ? const Color(0xFF00C2A8)
                                : Colors.transparent,
                            width: 2.5,
                          ),
                        ),
                      ),
                      child: Column(
                        mainAxisSize: MainAxisSize.min,
                        children: [
                          Icon(
                            tabs[i].$1,
                            size: 20,
                            color: active
                                ? const Color(0xFF00C2A8)
                                : Colors.white70,
                          ),
                          const SizedBox(height: 3),
                          Text(
                            tabs[i].$2,
                            style: TextStyle(
                              fontSize: 12,
                              color: active
                                  ? const Color(0xFF00C2A8)
                                  : Colors.white70,
                            ),
                          ),
                        ],
                      ),
                    ),
                  );
                }),
              ),
            ),
          ),
          if (_localizationError.isNotEmpty && !_localizationReady)
            Container(
              width: double.infinity,
              color: Colors.red.shade900.withValues(alpha: 0.7),
              padding: const EdgeInsets.symmetric(horizontal: 14, vertical: 6),
              child: Text('Localization Alert: $_localizationError',
                  style: const TextStyle(fontSize: 12)),
            ),
          Expanded(
            child: IndexedStack(
              index: _tabIndex,
              children: [
                _buildLauncherTab(),
                _buildCameraTab(),
                _buildYoloTab(),
                _buildMapTab(),
                _buildActivityTab(),
                _buildStatusTab(),
                _buildDriveTab(),
              ],
            ),
          ),
        ],
      ),
    );
  }

  Widget _buildLauncherTab() {
    return ListView(
      padding: const EdgeInsets.all(16),
      children: [
        if (_wsl.isSupported) ...[
          const Text('Windows EXE — WSL2 Stack Launcher',
              style: TextStyle(fontSize: 18, fontWeight: FontWeight.bold)),
          const SizedBox(height: 10),
          Wrap(
            spacing: 10,
            runSpacing: 10,
            children: [
              FilledButton.icon(
                onPressed: () async {
                  final msg = await _wsl.startMode('full', onLog: (s) {
                    if (!mounted) return;
                    setState(() {
                      _wslLog = ('$_wslLog$s');
                      if (_wslLog.length > 2500) {
                        _wslLog = _wslLog.substring(_wslLog.length - 2500);
                      }
                    });
                  });
                  if (mounted) setState(() => _wslLog = '$msg\n$_wslLog');
                },
                icon: const Icon(Icons.rocket_launch),
                label: const Text('Launch Full AMCL + YOLO (WSL)'),
              ),
              FilledButton.tonalIcon(
                onPressed: () async {
                  final msg = await _wsl.startMode('auto', onLog: (s) {
                    if (!mounted) return;
                    setState(() {
                      _wslLog = ('$_wslLog$s');
                      if (_wslLog.length > 2500) {
                        _wslLog = _wslLog.substring(_wslLog.length - 2500);
                      }
                    });
                  });
                  if (mounted) setState(() => _wslLog = '$msg\n$_wslLog');
                },
                icon: const Icon(Icons.auto_mode),
                label: const Text('Launch Auto-Map Stack (WSL)'),
              ),
              OutlinedButton.icon(
                onPressed: () async {
                  final msg = await _wsl.stopAll();
                  if (mounted) setState(() => _wslLog = '$_wslLog\n$msg\n');
                },
                icon: const Icon(Icons.power_settings_new),
                label: const Text('Stop WSL Stack'),
              ),
            ],
          ),
          if (_wslLog.isNotEmpty) ...[
            const SizedBox(height: 10),
            Container(
              height: 110,
              padding: const EdgeInsets.all(8),
              decoration: BoxDecoration(
                color: Colors.black54,
                borderRadius: BorderRadius.circular(6),
                border: Border.all(color: Colors.white12),
              ),
              child: SingleChildScrollView(
                reverse: true,
                child: Text(_wslLog,
                    style: const TextStyle(fontFamily: 'monospace', fontSize: 11)),
              ),
            ),
          ],
          const Divider(height: 28),
        ],
        const Text('Auto-Mapping & Mode Orchestration',
            style: TextStyle(fontSize: 18, fontWeight: FontWeight.bold)),
        const SizedBox(height: 12),
        Wrap(
          spacing: 10,
          runSpacing: 10,
          children: [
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
            OutlinedButton.icon(
              onPressed: () => _publishString(
                '/exploration_cmd',
                _explorationStatus == 'paused' ? 'resume' : 'pause',
              ),
              icon: Icon(_explorationStatus == 'paused'
                  ? Icons.play_arrow
                  : Icons.pause),
              label: Text(_explorationStatus == 'paused' ? 'Resume' : 'Pause'),
            ),
            FilledButton.icon(
              style: FilledButton.styleFrom(backgroundColor: Colors.red.shade700),
              onPressed: () {
                _publishString('/orchestrator_cmd', 'stop');
                _publishCmdVel(0.0, 0.0);
              },
              icon: const Icon(Icons.stop),
              label: const Text('Emergency STOP'),
            ),
          ],
        ),
        const SizedBox(height: 20),
        _statusTile('Orchestrator State', _orchestratorState),
        _statusTile('Localization State',
            '$_localizationState (ready=$_localizationReady)'),
        _statusTile('Exploration Status', _explorationStatus),
        _statusTile('Navigation Status', _navStatus),
        _statusTile('Human Activity', _personActivity),
      ],
    );
  }

  Widget _buildCameraTab() {
    return Padding(
      padding: const EdgeInsets.all(12),
      child: Row(
        children: [
          Expanded(
              child: _cameraCard('Overhead / Upper View',
                  _overheadRawJpeg ?? _yoloOverheadJpeg)),
          const SizedBox(width: 10),
          Expanded(
              child: _cameraCard(
                  'Corner / Main Room View', _cornerRawJpeg ?? _yoloCornerJpeg)),
          const SizedBox(width: 10),
          Expanded(child: _cameraCard('TurtleBot3 Onboard Live', _tb3Jpeg)),
        ],
      ),
    );
  }

  Widget _buildYoloTab() {
    return Padding(
      padding: const EdgeInsets.all(12),
      child: Column(
        children: [
          Row(
            children: [
              Chip(
                label: Text('Detected Activity: $_personActivity'),
                backgroundColor: _personActivity == 'Staying'
                    ? Colors.red.withValues(alpha: 0.3)
                    : Colors.teal.withValues(alpha: 0.3),
              ),
              const SizedBox(width: 12),
              Text('Nav Status: $_navStatus'),
            ],
          ),
          const SizedBox(height: 10),
          Expanded(
            child: Row(
              children: [
                Expanded(
                    child: _cameraCard('YOLO Overhead', _yoloOverheadJpeg)),
                const SizedBox(width: 12),
                Expanded(child: _cameraCard('YOLO Corner', _yoloCornerJpeg)),
              ],
            ),
          ),
        ],
      ),
    );
  }

  Widget _buildMapTab() {
    return Row(
      children: [
        // Left panel matching EXE Mode + Robot telemetry
        Container(
          width: 260,
          color: const Color(0xFF161B22),
          padding: const EdgeInsets.all(12),
          child: Column(
            crossAxisAlignment: CrossAxisAlignment.start,
            children: [
              const Text('Mode', style: TextStyle(fontWeight: FontWeight.bold)),
              const SizedBox(height: 8),
              Wrap(
                spacing: 6,
                runSpacing: 6,
                children: [
                  ChoiceChip(
                    label: const Text('Pan'),
                    selected: _toolMode == MapToolMode.pan,
                    onSelected: (_) => setState(() => _toolMode = MapToolMode.pan),
                  ),
                  ChoiceChip(
                    label: const Text('Send goal'),
                    selected: _toolMode == MapToolMode.sendGoal,
                    onSelected: (_) =>
                        setState(() => _toolMode = MapToolMode.sendGoal),
                  ),
                  ChoiceChip(
                    label: const Text('Set start pose'),
                    selected: _toolMode == MapToolMode.setInitialPose,
                    onSelected: (_) =>
                        setState(() => _toolMode = MapToolMode.setInitialPose),
                  ),
                ],
              ),
              const Divider(height: 24),
              const Text('Robot', style: TextStyle(fontWeight: FontWeight.bold)),
              const SizedBox(height: 8),
              _kv('Pose from', _poseSource),
              _kv('Position',
                  '${_robotX.toStringAsFixed(2)}, ${_robotY.toStringAsFixed(2)} m'),
              _kv('Heading',
                  '${(_robotYaw * 180 / pi).toStringAsFixed(0)}°'),
              _kv('Nav status', _navStatus),
              _kv('Localization',
                  _localizationReady ? 'READY' : _localizationState),
              const Divider(height: 24),
              Row(
                children: [
                  Expanded(
                    child: TextField(
                      controller: _goalXCtrl,
                      decoration: const InputDecoration(
                          isDense: true,
                          labelText: 'X (m)',
                          border: OutlineInputBorder()),
                    ),
                  ),
                  const SizedBox(width: 6),
                  Expanded(
                    child: TextField(
                      controller: _goalYCtrl,
                      decoration: const InputDecoration(
                          isDense: true,
                          labelText: 'Y (m)',
                          border: OutlineInputBorder()),
                    ),
                  ),
                ],
              ),
              const SizedBox(height: 8),
              SizedBox(
                width: double.infinity,
                child: FilledButton(
                  onPressed: _canDispatchGoals
                      ? () => _publishGoal(
                            double.tryParse(_goalXCtrl.text) ?? 0.0,
                            double.tryParse(_goalYCtrl.text) ?? 0.0,
                          )
                      : null,
                  child: const Text('Send Goal'),
                ),
              ),
            ],
          ),
        ),
        const VerticalDivider(width: 1),
        Expanded(
          child: LayoutBuilder(
            builder: (context, constraints) {
              return GestureDetector(
                onTapUp: (details) {
                  if (_mapWidth <= 0 ||
                      _mapHeight <= 0 ||
                      _toolMode == MapToolMode.pan) {
                    return;
                  }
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
                child: ClipRect(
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
                ),
              );
            },
          ),
        ),
      ],
    );
  }

  Widget _buildActivityTab() {
    return ListView.builder(
      padding: const EdgeInsets.all(16),
      itemCount: _activityLog.length,
      itemBuilder: (_, i) => ListTile(
        dense: true,
        leading: const Icon(Icons.directions_walk, size: 18),
        title: Text(_activityLog[i]),
      ),
    );
  }

  Widget _buildStatusTab() {
    return ListView(
      padding: const EdgeInsets.all(16),
      children: [
        _statusTile('ROSBridge WebSocket', _wsStatus),
        _statusTile('Orchestrator (/orchestrator_state)', _orchestratorState),
        _statusTile('Localization (/localization_state)', _localizationState),
        _statusTile('Localization Ready', _localizationReady.toString()),
        _statusTile('Localization Error',
            _localizationError.isEmpty ? 'None' : _localizationError),
        _statusTile('Exploration (/exploration_status)', _explorationStatus),
        _statusTile('Navigation (/nav_status)', _navStatus),
        _statusTile('Pose Source', _poseSource),
        _statusTile(
            'Map Dimensions', '${_mapWidth}x$_mapHeight @ ${_mapRes}m'),
      ],
    );
  }

  Widget _buildDriveTab() {
    return Row(
      children: [
        Expanded(
          flex: 3,
          child: Padding(
            padding: const EdgeInsets.all(12),
            child: _cameraCard(
                'TurtleBot3 Onboard Camera (/tb3_camera/image_raw/compressed)',
                _tb3Jpeg),
          ),
        ),
        Container(
          width: 280,
          color: const Color(0xFF161B22),
          padding: const EdgeInsets.all(14),
          child: Column(
            crossAxisAlignment: CrossAxisAlignment.start,
            children: [
              const Text('Odometry',
                  style: TextStyle(fontWeight: FontWeight.bold)),
              const SizedBox(height: 8),
              _kv('Position',
                  'x ${_robotX.toStringAsFixed(2)} m  y ${_robotY.toStringAsFixed(2)} m'),
              _kv('Heading',
                  '${(_robotYaw * 180 / pi).toStringAsFixed(0)}°'),
              _kv('Measured',
                  '${_measLin.toStringAsFixed(2)} m/s  ${_measAng.toStringAsFixed(2)} rad/s'),
              _kv('Command',
                  '${_cmdLin.toStringAsFixed(2)} m/s  ${_cmdAng.toStringAsFixed(2)} rad/s'),
              const Spacer(),
              Center(
                child: Column(
                  children: [
                    IconButton.filledTonal(
                      onPressed: () => _publishCmdVel(_teleopLin, 0.0),
                      icon: const Icon(Icons.keyboard_arrow_up),
                    ),
                    const SizedBox(height: 6),
                    Row(
                      mainAxisAlignment: MainAxisAlignment.center,
                      children: [
                        IconButton.filledTonal(
                          onPressed: () => _publishCmdVel(0.0, _teleopAng),
                          icon: const Icon(Icons.rotate_left),
                        ),
                        const SizedBox(width: 8),
                        FilledButton(
                          style: FilledButton.styleFrom(
                              backgroundColor: Colors.red.shade600),
                          onPressed: () => _publishCmdVel(0.0, 0.0),
                          child: const Text('STOP'),
                        ),
                        const SizedBox(width: 8),
                        IconButton.filledTonal(
                          onPressed: () => _publishCmdVel(0.0, -_teleopAng),
                          icon: const Icon(Icons.rotate_right),
                        ),
                      ],
                    ),
                    const SizedBox(height: 6),
                    IconButton.filledTonal(
                      onPressed: () => _publishCmdVel(-_teleopLin, 0.0),
                      icon: const Icon(Icons.keyboard_arrow_down),
                    ),
                  ],
                ),
              ),
              const Spacer(),
              const Text('Speed',
                  style: TextStyle(fontWeight: FontWeight.bold)),
              Text('Linear: ${_teleopLin.toStringAsFixed(2)} m/s'),
              Slider(
                min: 0.05,
                max: 0.30,
                value: _teleopLin,
                onChanged: (v) => setState(() => _teleopLin = v),
              ),
              Text('Angular: ${_teleopAng.toStringAsFixed(2)} rad/s'),
              Slider(
                min: 0.2,
                max: 1.5,
                value: _teleopAng,
                onChanged: (v) => setState(() => _teleopAng = v),
              ),
            ],
          ),
        ),
      ],
    );
  }

  Widget _kv(String k, String v) {
    return Padding(
      padding: const EdgeInsets.symmetric(vertical: 3),
      child: Row(
        mainAxisAlignment: MainAxisAlignment.spaceBetween,
        children: [
          Text(k, style: const TextStyle(color: Colors.white60, fontSize: 12)),
          const SizedBox(width: 8),
          Flexible(
            child: Text(
              v,
              textAlign: TextAlign.right,
              overflow: TextOverflow.ellipsis,
              style: const TextStyle(fontSize: 12),
            ),
          ),
        ],
      ),
    );
  }

  Widget _statusTile(String title, String val) {
    return Card(
      child: ListTile(
        title: Text(title),
        trailing: Text(val,
            style: const TextStyle(
                color: Color(0xFF00C2A8), fontWeight: FontWeight.w600)),
      ),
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
            Expanded(
              child: Container(
                width: double.infinity,
                color: Colors.black,
                alignment: Alignment.center,
                child: jpeg != null
                    ? Image.memory(jpeg,
                        fit: BoxFit.contain, gaplessPlayback: true)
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

    if (trail.length > 1) {
      final p = Path()
        ..moveTo(
            _toCanvas(trail.first, size).dx, _toCanvas(trail.first, size).dy);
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

    _drawPath(canvas, size, plannedPath, Colors.cyanAccent, 2.2);
    _drawPath(canvas, size, smoothedPath, Colors.greenAccent, 3.0);

    final scanPaint = Paint()..color = Colors.redAccent;
    for (final pt in scanPts) {
      canvas.drawCircle(_toCanvas(pt, size), 2.0, scanPaint);
    }

    if (goalPoint != null) {
      final gc = _toCanvas(goalPoint!, size);
      canvas.drawCircle(gc, 7, Paint()..color = Colors.amberAccent);
    }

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

  void _drawPath(
      Canvas canvas, Size size, List<Offset> pts, Color color, double w) {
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
