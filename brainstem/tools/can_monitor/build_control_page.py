"""Bundle the control console's read-only preflight view into its existing HTML route."""
import argparse
from pathlib import Path

ROOT=Path(__file__).absolute().parent
BEGIN="<!-- BEGIN PREFLIGHT -->"
END="<!-- END PREFLIGHT -->"

def build(page,source):
    if page.count(BEGIN)!=1 or page.count(END)!=1 or page.index(END)<page.index(BEGIN):
        raise ValueError("Missing or ambiguous preflight block")
    if "</script" in source.lower():
        raise ValueError("Script would escape the inline HTML block")
    left,rest=page.split(BEGIN)
    _,right=rest.split(END)
    return left+BEGIN+"\n<script>\n"+source.rstrip()+"\n</script>\n"+END+right

if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--check",action="store_true");a=p.parse_args()
    path=ROOT/"control.html"
    original=path.read_text(encoding="utf-8")
    result=build(original,(ROOT/"preflight_view.js").read_text(encoding="utf-8"))
    if a.check and result!=original:raise SystemExit("Rebuild control.html before deployment")
    if not a.check and result!=original:path.write_bytes(result.encode("utf-8"))
