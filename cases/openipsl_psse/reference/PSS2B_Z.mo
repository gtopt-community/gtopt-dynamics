model PSS2B_Z "OpenIPSL Controls.PSSE.PSS.PSS2B, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.PSS.PSS2B(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end PSS2B_Z;
