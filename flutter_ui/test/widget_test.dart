import 'package:flutter/material.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:surveillance_app/main.dart';

void main() {
  testWidgets('Dashboard renders auto-mapping and 3 camera panels',
      (WidgetTester tester) async {
    tester.view.physicalSize = const Size(1600, 1200);
    tester.view.devicePixelRatio = 1.0;
    addTearDown(tester.view.resetPhysicalSize);

    await tester.pumpWidget(const SurveillanceApp());
    expect(find.text('Start Auto-Map (SLAM)'), findsOneWidget);
    expect(find.text('Save Map & Switch to AMCL'), findsOneWidget);
    expect(find.text('Overhead / Upper View'), findsOneWidget);
    expect(find.text('Corner / Main Room View'), findsOneWidget);

    await tester.drag(find.byType(ListView), const Offset(0, -500));
    await tester.pumpAndSettle();
    expect(find.text('TurtleBot3 Onboard Live'), findsOneWidget);
  });
}
