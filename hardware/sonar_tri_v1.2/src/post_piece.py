"""after eco_piece.py: title, text sizes of the new footprints (a reload is needed before their texts can be touched)"""
import pcbnew, sys
b = pcbnew.LoadBoard(sys.argv[1])
for d in b.GetDrawings():
    if d.GetClass() == "PCB_TEXT" and d.GetText().startswith("SONAR POD"): d.SetText("SONAR POD v1.2")
for f in b.GetFootprints():
    f.Value().SetVisible(False)
    if f.GetReference().startswith(("SJ", "R62")) or f.GetReference() in ("R42", "R43", "R54", "C17", "R63"):
        f.Reference().SetVisible(True); f.Reference().SetLayer(pcbnew.F_SilkS)
pcbnew.SaveBoard(sys.argv[2], b); print("post ok")
