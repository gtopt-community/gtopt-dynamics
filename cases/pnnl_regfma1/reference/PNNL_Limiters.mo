within ;
package PNNL_Limiters
  "OpenIPSL's PNNL REGFM_A1 validation cases with the other current limiters of OpenIPSL (the virtual resistor, none); the clamp is OpenIPSL's own test"
  model Fault05sVR
    extends OpenIPSL.Tests.GFCs.GFMs.REGFMA1.PNNL.Fault05s(GFC(redeclare
          OpenIPSL.Electrical.GFCs.GFMs.REGFMA1.Components.CurrentLimiters.VirtualResistor
          currentLimiter));
  end Fault05sVR;
  model Fault05sHIVR
    extends OpenIPSL.Tests.GFCs.GFMs.REGFMA1.PNNL.Fault05sHI(GFC(redeclare
          OpenIPSL.Electrical.GFCs.GFMs.REGFMA1.Components.CurrentLimiters.VirtualResistor
          currentLimiter));
  end Fault05sHIVR;
  model Fault01sVR
    extends OpenIPSL.Tests.GFCs.GFMs.REGFMA1.PNNL.Fault01s(GFC(redeclare
          OpenIPSL.Electrical.GFCs.GFMs.REGFMA1.Components.CurrentLimiters.VirtualResistor
          currentLimiter));
  end Fault01sVR;
  model Fault05sHINoLimit
    extends OpenIPSL.Tests.GFCs.GFMs.REGFMA1.PNNL.Fault05sHI(GFC(redeclare
          OpenIPSL.Electrical.GFCs.GFMs.REGFMA1.Components.CurrentLimiters.NoLimit
          currentLimiter));
  end Fault05sHINoLimit;
end PNNL_Limiters;
