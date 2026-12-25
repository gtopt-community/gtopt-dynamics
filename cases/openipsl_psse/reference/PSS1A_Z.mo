model PSS1A_Z "PSS1A = OpenIPSL Controls.PSSE.PSS.IEEEST with A3..A6 = 0, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.PSS.IEEEST(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)),
    iEEEST(A_3 = 0, A_4 = 0, A_5 = 0, A_6 = 0));
end PSS1A_Z;
