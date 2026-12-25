model GENROU_Z "OpenIPSL Machines.PSSE.GENROU, load at constant impedance"
  extends OpenIPSL.Tests.Machines.PSSE.GENROU(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end GENROU_Z;
