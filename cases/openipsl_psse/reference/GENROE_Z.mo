model GENROE_Z "OpenIPSL Machines.PSSE.GENROE, load at constant impedance"
  extends OpenIPSL.Tests.Machines.PSSE.GENROE(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end GENROE_Z;
