model IEEET1_Z "OpenIPSL Controls.PSSE.ES.IEEET1, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.ES.IEEET1(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end IEEET1_Z;
