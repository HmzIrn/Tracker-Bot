import 'package:flutter/material.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:surveillance_app/main.dart';

void main() {
  testWidgets('EXE-matched 7-tab dashboard renders cleanly',
      (WidgetTester tester) async {
    tester.view.physicalSize = const Size(1600, 1000);
    tester.view.devicePixelRatio = 1.0;
    addTearDown(tester.view.resetPhysicalSize);

    await tester.pumpWidget(const SurveillanceApp());
    for (final tab in [
      'Launcher',
      'Camera',
      'YOLO',
      'Map',
      'Activity',
      'Status',
      'Drive',
    ]) {
      expect(find.text(tab), findsOneWidget);
    }

    await tester.tap(find.text('Drive'));
    await tester.pumpAndSettle();
    expect(find.text('Odometry'), findsOneWidget);

    await tester.tap(find.text('Launcher'));
    await tester.pumpAndSettle();
    expect(find.text('Start Auto-Map (SLAM)'), findsOneWidget);
  });
}
