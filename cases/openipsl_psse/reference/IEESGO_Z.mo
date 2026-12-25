model IEESGO_Z "OpenIPSL Controls.PSSE.TG.IEESGO, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.TG.IEESGO(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end IEESGO_Z;
