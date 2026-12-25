model PSS2A_Z "OpenIPSL Controls.PSSE.PSS.PSS2A, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.PSS.PSS2A(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end PSS2A_Z;
