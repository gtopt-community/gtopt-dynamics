model ESST1A_Z "OpenIPSL Controls.PSSE.ES.ESST1A, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.ES.ESST1A(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end ESST1A_Z;
