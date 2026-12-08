function app = start_spartan_handoff(visible)
% Open the handoff scenario, ready to run without a PolyFly baseline.
if nargin < 1, visible = 'on'; end
rotortm_add_paths;
app = PolyFlyWorkbench(visible);
app.Window.Name = 'RotorTM | Spartan handoff (16 m)';
app.HandoffTakeoff = true;
app.TakeoffHeight.Value = .95;
app.Goal.Value = '16 0 0.389';
app.SpartanSpeed.Value = 3;
app.TrackingStep.Value = 3;
app.ObstaclesTable.Data = [5 .28 .6 .35 .75 1.2];
app.applyKind();
app.invalidate();
app.say('Handoff preset: 0.50 m + 0.45 m prescribed ascent, then Spartan at 10 Hz to the +X goal 16 m away. Click Run Spartan.');
end
