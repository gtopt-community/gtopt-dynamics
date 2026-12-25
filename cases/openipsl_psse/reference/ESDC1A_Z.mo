model ESDC1A_Z "OpenIPSL Controls.PSSE.ES.ESDC1A, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.ES.ESDC1A(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end ESDC1A_Z;
