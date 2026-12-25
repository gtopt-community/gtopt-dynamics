package REECC1_Z "OpenIPSL BESSPlant (REGCA1 + REECCU1 + REPCA1) and SOC variants, with gtopt's REGCA data"
  model BESSPlant
    "OpenIPSL's BESSPlant with Zerox = 0.05 (the test sets Brkpt = 0.1 below the default Zerox = 0.5; gtopt requires zerox < brkpt and its case uses 0.05)"
    extends OpenIPSL.Tests.Renewable.PSSE.BESSPlant(bESS(RenewableGenerator(
      Zerox=0.05)));
  end BESSPlant;
  model BESSPlantSOCmin
    "BESSPlant (Zerox = 0.05) with T = 0.1 s and SOCini = 0.3: the SOC reaches SOCmin; the SOC integrator starts at 0 (OpenIPSL's y_start = p00 starts the SOC at SOCini - p00)"
    extends BESSPlant(bESS(RenewableController(
      T=0.1, SOCini=0.3, integrator1(y_start=0))));
  end BESSPlantSOCmin;
  model BESSPlantSOCminAsIs
    "BESSPlantSOCmin with OpenIPSL's y_start = p00 (the documented difference)"
    extends BESSPlant(bESS(RenewableController(
      T=0.1, SOCini=0.3)));
  end BESSPlantSOCminAsIs;
end REECC1_Z;
