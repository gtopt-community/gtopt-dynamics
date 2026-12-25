model WEHGOV_Z "OpenIPSL Controls.PSSE.TG.WEHGOV, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.TG.WEHGOV(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end WEHGOV_Z;
