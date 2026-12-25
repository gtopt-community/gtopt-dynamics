model IEEEG2_Z "OpenIPSL Controls.PSSE.TG.IEEEG2, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.TG.IEEEG2(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end IEEEG2_Z;
