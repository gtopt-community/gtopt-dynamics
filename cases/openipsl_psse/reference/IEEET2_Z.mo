model IEEET2_Z "OpenIPSL Controls.PSSE.ES.IEEET2, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.ES.IEEET2(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end IEEET2_Z;
