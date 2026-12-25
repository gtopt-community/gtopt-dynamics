model ST5B_Z "OpenIPSL Controls.PSSE.ES.ST5B, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.ES.ST5B(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end ST5B_Z;
