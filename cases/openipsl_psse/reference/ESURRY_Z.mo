model ESURRY_Z "OpenIPSL Controls.PSSE.ES.ESURRY, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.ES.ESURRY(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end ESURRY_Z;
