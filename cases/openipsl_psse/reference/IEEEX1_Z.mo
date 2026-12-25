model IEEEX1_Z "OpenIPSL Controls.PSSE.ES.IEEEX1, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.ES.IEEEX1(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end IEEEX1_Z;
