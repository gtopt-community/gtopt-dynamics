model EXAC2_Z "OpenIPSL Controls.PSSE.ES.EXAC2, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.ES.EXAC2(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end EXAC2_Z;
