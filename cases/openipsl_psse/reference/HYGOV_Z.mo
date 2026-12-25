model HYGOV_Z "OpenIPSL Controls.PSSE.TG.HYGOV, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.TG.HYGOV(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end HYGOV_Z;
