model WPIDHY_Z "OpenIPSL Controls.PSSE.TG.WPIDHY, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.TG.WPIDHY(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end WPIDHY_Z;
