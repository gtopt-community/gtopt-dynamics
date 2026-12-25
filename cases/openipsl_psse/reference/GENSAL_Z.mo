model GENSAL_Z "OpenIPSL Machines.PSSE.GENSAL, load at constant impedance"
  extends OpenIPSL.Tests.Machines.PSSE.GENSAL(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end GENSAL_Z;
