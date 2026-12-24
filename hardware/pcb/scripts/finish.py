import sys, pcbnew as P
sys.argv=[sys.argv[0],'place']
import importlib.util
spec=importlib.util.spec_from_file_location('g','/home/claude/pcb/gen_pcb.py'); g=importlib.util.module_from_spec(spec); spec.loader.exec_module(g)
sizes={"arm-audio-board":(64,48),"arm-mic-board":(50,30)}
for n,(W,H) in sizes.items():
    path=f"{n}/{n}.kicad_pcb"; b=P.LoadBoard(path)
    for z in list(b.Zones()): b.Remove(z)
    for f in b.GetFootprints():
        if f.GetReference().startswith("H"): f.Reference().SetVisible(False)
        if n=="arm-audio-board" and f.GetReference()=="J1":
            for p in f.Pads():
                if p.GetNumber()=="3": p.SetZoneConnection(P.ZONE_CONNECTION_FULL)
    g.gnd_zone(b,P.F_Cu,W,H); g.gnd_zone(b,P.B_Cu,W,H)
    P.ZONE_FILLER(b).Fill(b.Zones())
    b.Save(path)
    P.WriteDRCReport(b,f"/tmp/{n}-drc.rpt",P.EDA_UNITS_MILLIMETRES,True)
    print(n, open(f"/tmp/{n}-drc.rpt").read()[-1200:])
