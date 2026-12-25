model TGOV1_Z "OpenIPSL Controls.PSSE.TG.TGOV1, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.TG.TGOV1(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end TGOV1_Z;
