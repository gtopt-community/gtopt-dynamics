model DC4B_Z "OpenIPSL Controls.PSSE.ES.DC4B, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.ES.DC4B(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end DC4B_Z;
