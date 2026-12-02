class WslLauncher {
  bool get isSupported => false;
  bool get isRunning => false;

  Future<String> startMode(String mode, {void Function(String)? onLog}) async {
    return 'WSL process launching is only available in the Windows .exe build.';
  }

  Future<String> stopAll() async {
    return 'WSL process stopping is only available in the Windows .exe build.';
  }
}
