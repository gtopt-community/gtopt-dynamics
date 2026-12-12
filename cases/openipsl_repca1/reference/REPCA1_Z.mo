package REPCA1_Z "OpenIPSL PVPlant (REGCA1 + REECB1 + REPCA1) and variants"
  model PVPlantQ
    "PVPlant (plant Q control) with REECB1 Trv = 0.02 s (gtopt's lags need T > 0)"
    extends OpenIPSL.Tests.Renewable.PSSE.PVPlant(pV(RenewableController(Trv=0.02)));
  end PVPlantQ;
  model PVPlantQP "PVPlantQ with P control (PFunctionality 1: fflag)"
    extends OpenIPSL.Tests.Renewable.PSSE.PVPlant(pV(PFunctionality=1,
      RenewableController(Trv=0.02), PlantController(Ddn=0)));
  end PVPlantQP;
  model PVPlantV
    "Plant V control (QFunctionality 5: refflag) with line drop compensation, Vref = Vcomp0 (gtopt's initial Vcomp: a steady start), fflag"
    extends OpenIPSL.Tests.Renewable.PSSE.PVPlant(pV(QFunctionality=5,
      PFunctionality=1, RenewableController(Trv=0.02),
      PlantController(Ddn=0, Vref=1.000104158047792)));
  end PVPlantV;
  model PVPlantVD
    "PVPlantV with reactive droop (vcflag false), Vref = V0 + Kc Q0"
    extends OpenIPSL.Tests.Renewable.PSSE.PVPlant(pV(QFunctionality=5,
      PFunctionality=1, RenewableController(Trv=0.02),
      PlantController(Ddn=0, vcflag=false, Vref=0.9988668639717238)));
  end PVPlantVD;
  model PVPlantVref1
    "Plant V control with OpenIPSL's default Vref = v_0 = 1 (not Vcomp0: no steady start)"
    extends OpenIPSL.Tests.Renewable.PSSE.PVPlant(pV(QFunctionality=5,
      PFunctionality=1, RenewableController(Trv=0.02), PlantController(Ddn=0)));
  end PVPlantVref1;
end REPCA1_Z;
