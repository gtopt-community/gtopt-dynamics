model ESST4B_Z "OpenIPSL ESST4B SMIB test, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.ES.ESST4B(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end ESST4B_Z;
