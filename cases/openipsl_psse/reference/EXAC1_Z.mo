model EXAC1_Z "OpenIPSL Controls.PSSE.ES.EXAC1, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.ES.EXAC1(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end EXAC1_Z;
