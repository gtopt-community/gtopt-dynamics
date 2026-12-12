model PINoWindupHold
  "OpenIPSL PI_No_Windup at its upper limit: the integrator should hold"
  // K_P = 1, K_I = 1, limits +-1, integrator starts at 0.  The input steps
  // to 2 at t = 1 s: K_P*u + x = 2 + x > 1, so y sits at V_RMAX = 1 from
  // then on.  A non-windup (IEEE 421.5) PI holds x at 0 while y = V_RMAX
  // and the input is positive; a plain PI integrates x = 2 (t - 1).
  OpenIPSL.NonElectrical.Continuous.PI_No_Windup pi(
    K_P = 1, K_I = 1, V_RMAX = 1, V_RMIN = -1, y_start_int = 0);
  Modelica.Blocks.Sources.Step u(height = 2, startTime = 1);
equation
  connect(u.y, pi.u);
  annotation (experiment(StopTime = 3));
end PINoWindupHold;
