model AC7B_Z "OpenIPSL AC7B SMIB test, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.ES.AC7B(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end AC7B_Z;
