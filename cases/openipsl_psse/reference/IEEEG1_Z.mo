model IEEEG1_Z "OpenIPSL Controls.PSSE.TG.IEEEG1, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.TG.IEEEG1(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end IEEEG1_Z;
