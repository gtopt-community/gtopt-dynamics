model AC8B_Z "OpenIPSL Controls.PSSE.ES.AC8B, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.ES.AC8B(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end AC8B_Z;
