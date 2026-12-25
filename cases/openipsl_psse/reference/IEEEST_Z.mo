model IEEEST_Z "OpenIPSL Controls.PSSE.PSS.IEEEST, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.PSS.IEEEST(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end IEEEST_Z;
