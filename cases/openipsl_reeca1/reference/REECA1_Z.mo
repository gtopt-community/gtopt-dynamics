package REECA1_Z "OpenIPSL REECA1 SMIB unit tests, load at constant impedance"
  model REECA1CurrentLimitP_Z "OpenIPSL REECA1CurrentLimitP, load at constant impedance"
    extends OpenIPSL.Tests.Renewable.PSSE.UnitTests.REECA1.REECA1CurrentLimitP(
      constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
  end REECA1CurrentLimitP_Z;
  model REECA1CurrentLimitQ_Z "OpenIPSL REECA1CurrentLimitQ, load at constant impedance"
    extends OpenIPSL.Tests.Renewable.PSSE.UnitTests.REECA1.REECA1CurrentLimitQ(
      constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
  end REECA1CurrentLimitQ_Z;
  model REECA1CurrentLimitCircle_Z "OpenIPSL REECA1CurrentLimitCircle, load at constant impedance"
    extends OpenIPSL.Tests.Renewable.PSSE.UnitTests.REECA1.REECA1CurrentLimitCircle(
      constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
  end REECA1CurrentLimitCircle_Z;
  model REECA1VoltageDipInjection_Z "OpenIPSL REECA1VoltageDipInjection, load at constant impedance"
    extends OpenIPSL.Tests.Renewable.PSSE.UnitTests.REECA1.REECA1VoltageDipInjection(
      constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
  end REECA1VoltageDipInjection_Z;
  model REECA1VoltageDipTiqHold_Z "OpenIPSL REECA1VoltageDipTiqHold, load at constant impedance"
    extends OpenIPSL.Tests.Renewable.PSSE.UnitTests.REECA1.REECA1VoltageDipTiqHold(
      constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
  end REECA1VoltageDipTiqHold_Z;
  model REECA1VoltageControl_Z "OpenIPSL REECA1VoltageControl, load at constant impedance"
    extends OpenIPSL.Tests.Renewable.PSSE.UnitTests.REECA1.REECA1VoltageControl(
      constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
  end REECA1VoltageControl_Z;
  model REECA1VoltageControlP_Z "OpenIPSL REECA1VoltageControlP, load at constant impedance"
    extends OpenIPSL.Tests.Renewable.PSSE.UnitTests.REECA1.REECA1VoltageControlP(
      constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
  end REECA1VoltageControlP_Z;
  model REECA1VoltageQControl_Z "OpenIPSL REECA1VoltageQControl, load at constant impedance"
    extends OpenIPSL.Tests.Renewable.PSSE.UnitTests.REECA1.REECA1VoltageQControl(
      constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
  end REECA1VoltageQControl_Z;
end REECA1_Z;
