import 'dart:convert';
import 'dart:io';

class WslLauncher {
  Process? _proc;

  bool get isSupported => Platform.isWindows;
  bool get isRunning => _proc != null;

  static const _rosWsWin =
      r'C:\Users\harry\Desktop\Semester 5\Internet Of Things\Project\Surveillance_Tracker_Bot\ros2_ws';

  Future<String> startMode(String mode, {void Function(String)? onLog}) async {
    if (!Platform.isWindows) return 'Unsupported platform';
    await stopAll();

    final String bashCmd;
    if (mode == 'auto') {
      bashCmd =
          "sed -i 's/\\r\$//' scripts/run_auto_mode.sh && bash scripts/run_auto_mode.sh hybrid";
    } else {
      bashCmd =
          'export GALLIUM_DRIVER=d3d12 && export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA && '
          'export ROS_DOMAIN_ID=30 && export TURTLEBOT3_MODEL=waffle && '
          'source /opt/ros/jazzy/setup.bash && source install/setup.bash && '
          'ros2 launch surveillance_sim surveillance_world.launch.py '
          'bridge_clock:=true robot:=true localization:=true nav:=true rosbridge:=true yolo:=true rviz:=true';
    }

    _proc = await Process.start(
      'wsl',
      ['-d', 'Ubuntu-24.04', '--cd', _rosWsWin, 'bash', '-lc', bashCmd],
    );

    _proc!.stdout.transform(utf8.decoder).listen((chunk) {
      if (onLog != null) onLog(chunk);
    });
    _proc!.stderr.transform(utf8.decoder).listen((chunk) {
      if (onLog != null) onLog(chunk);
    });
    _proc!.exitCode.then((code) {
      if (onLog != null) onLog('\n[WSL exited with code $code]\n');
      _proc = null;
    });

    return 'Started WSL ($mode) stack...';
  }

  Future<String> stopAll() async {
    if (_proc != null) {
      _proc!.kill(ProcessSignal.sigint);
      _proc = null;
    }
    if (Platform.isWindows) {
      await Process.run('wsl', [
        '-d',
        'Ubuntu-24.04',
        'bash',
        '-lc',
        'pkill -INT -f auto_map_manager 2>/dev/null || true; '
            'pkill -INT -f ros2 2>/dev/null || true; '
            'pkill -INT ruby 2>/dev/null || true',
      ]);
    }
    return 'Stopped WSL ROS processes.';
  }
}
