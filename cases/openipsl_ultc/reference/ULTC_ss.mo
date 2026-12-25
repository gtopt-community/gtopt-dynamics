package ULTC_ss "OpenIPSL Tests.Branches.Generic.ULTC from a steady state"
  model ULTC_ss "OpenIPSL ULTC test, load v_0 at its load-flow voltage"
    // The one change: the ExponentialRecovery load keeps the default
    // v_0 = 1 p.u. in OpenIPSL, while |V4| = 1.0023575 p.u. at the load
    // flow of the test (m0 = 1.0375); with xp(start = 0) it then starts
    // off its equilibrium.  v_0 / angle_0 at the load flow make t = 0 a
    // steady state, as gtopt-dynamics initialises it.
    extends OpenIPSL.Tests.Branches.Generic.ULTC(
      load(v_0 = 1.0023575315346647, angle_0 = -0.4024053108825756));
  end ULTC_ss;
end ULTC_ss;
