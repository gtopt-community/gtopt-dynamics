package REECB1_Z "REGCA1 + REECB1 (OpenIPSL PV) on the SMIB of the REECA1 unit tests, load at constant impedance"
  partial model SMIBREECB1
    "The data of OpenIPSL.Tests.Renewable.PSSE.UnitTests.REECA1.BaseClasses.SMIBREECA1 with REECB1 in OpenIPSL's PV"
    extends OpenIPSL.Tests.BaseClasses.SMIB(SysData(fn=60),
      pwFault(R=Xf/10, X=Xf, t1=2, t2=2.15),
      constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
    parameter Boolean pqflag=true;
    parameter Real Kqv=5;
    parameter Real Vdip=0.9;
    parameter Real Vup=1.1;
    parameter Real vref0=0;
    parameter Real Tiq=0.02;
    parameter Real Xf=0.15;
    parameter Integer QF=1 "QFunctionality of PV";
    parameter Real Kqp=0;
    parameter Real Kqi=0.1;
    parameter Real Kvp=0;
    parameter Real Kvi=0;
    OpenIPSL.Electrical.Renewables.PSSE.PV wind(
      M_b=100000000,
      P_0=40000000,
      Q_0=5416582.037,
      v_0=1,
      angle_0=0.0706207996,
      QFunctionality=QF,
      PFunctionality=0,
      redeclare OpenIPSL.Electrical.Renewables.PSSE.InverterInterface.REGCA1
        RenewableGenerator(Lvplsw=false, Tg=0.02, rrpwr=10, Brkpt=0.9,
        Zerox=0.5, Lvpl1=1.22, Volim=2, lvpnt1=0.3, lvpnt0=0.2, Iolim=-1.3,
        Tfltr=0.02, Khv=0.7, Iqrmax=999, Iqrmin=-999),
      redeclare OpenIPSL.Electrical.Renewables.PSSE.ElectricalController.REECB1
        RenewableController(pqflag=pqflag, Vdip=Vdip, Vup=Vup, Trv=0.02,
        dbd1=0, dbd2=0, Kqv=Kqv, Iqh1=1.5, Iql1=-1.5, vref0=vref0, Tp=0.05,
        Qmax=0.5, Qmin=-0.5, Vmax=1.1, Vmin=0.9, Kqp=Kqp, Kqi=Kqi, Kvp=Kvp,
        Kvi=Kvi, Tiq=Tiq, dPmax=99, dPmin=-99, Pmax=1, Pmin=0, Imax=1.1,
        Tpord=0.04),
      redeclare OpenIPSL.Electrical.Renewables.PSSE.PlantController.REPCA1
        PlantController);
  equation
    connect(wind.pwPin, GEN1.p);
  end SMIBREECB1;
  model REECB1CurrentLimitP
    extends SMIBREECB1(pqflag=true, Kqv=5, Xf=0.15);
  end REECB1CurrentLimitP;
  model REECB1CurrentLimitQ
    extends SMIBREECB1(pqflag=false, Kqv=2, Xf=0.05);
  end REECB1CurrentLimitQ;
  model REECB1CurrentLimitCircle
    extends SMIBREECB1(pqflag=false, Kqv=0, Vdip=-99, Vup=99, Xf=0.2);
  end REECB1CurrentLimitCircle;
  model REECB1VoltageDipInjection
    extends SMIBREECB1(pqflag=true, Kqv=0.5, vref0=1.05, Tiq=10, Xf=0.25);
  end REECB1VoltageDipInjection;
  model REECB1VoltageDipTiqHold
    extends SMIBREECB1(pqflag=true, Kqv=0, Xf=0.25);
  end REECB1VoltageDipTiqHold;
  model REECB1VoltageControl
    extends SMIBREECB1(pqflag=false, Kqv=0, Vdip=-99, Vup=99, Xf=0.1, QF=2, Kvp=0.5, Kvi=120);
  end REECB1VoltageControl;
  model REECB1VoltageControlP
    extends SMIBREECB1(pqflag=true, Kqv=0, Vdip=-99, Vup=99, Xf=0.1, QF=2, Kvp=0.5, Kvi=120);
  end REECB1VoltageControlP;
  model REECB1VoltageQControl
    extends SMIBREECB1(pqflag=false, Kqv=0, Vdip=-99, Vup=99, Xf=0.1, QF=3, Kqp=0.5, Kqi=20, Kvp=0.5, Kvi=120);
  end REECB1VoltageQControl;
end REECB1_Z;
