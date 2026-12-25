model ESDC2A_Z "OpenIPSL Controls.PSSE.ES.ESDC2A, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.ES.ESDC2A(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end ESDC2A_Z;
