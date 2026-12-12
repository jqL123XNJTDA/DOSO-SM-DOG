"""Make a time-labelled excerpt of a completed V67 box-standing trajectory."""
import argparse, csv, json, subprocess
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont
from supported_replay import load, use_row
from run import ORDER, mj, np, scene, imageio_ffmpeg

def make(report,snapshot,out,mode="blend_to_nominal",note=None):
    s=load(report,snapshot,mode,note)
    rows,m,d,ix=s.rows,s.model,s.data,s.ix
    sample_times=np.asarray([r["time_s"] for r in rows])
    rw,rh=720,444
    m.vis.global_.offwidth=rw; m.vis.global_.offheight=rh
    m.geom_rgba[ix["box"]]=[.78,.45,.20,1.]
    opt=mj.MjvOption(); opt.geomgroup[3]=0
    cam=mj.MjvCamera(); cam.azimuth=113; cam.elevation=-11; cam.distance=.98; cam.lookat[:]=[0,0,.178]
    fonts={}
    for size,bold in [(28,True),(19,False),(17,False),(14,False),(22,True),(14,True)]:
        fonts[(size,bold)]=ImageFont.truetype("C:/Windows/Fonts/msyh"+("bd" if bold else "")+".ttc",size)
    def text(pos,s,size=17,col="#293e45",bold=False):
        p.text(pos,s,font=fonts[(size,bold)],fill=col)
    w,h,fps=1016,600,25
    cmd=[imageio_ffmpeg.get_ffmpeg_exe(),"-loglevel","error","-y","-f","rawvideo","-pix_fmt","rgb24","-s",f"{w}x{h}",
         "-r",str(fps),"-i","-","-an","-c:v","libx264","-crf","19","-preset","veryfast","-pix_fmt","yuv420p","-movflags","+faststart",str(out)]
    out.parent.mkdir(parents=True,exist_ok=True)
    duration=round(sample_times[-1],4)
    prefix=min(max(6.,float(s.case.get("ramp_s",4))+2),duration)
    times=np.arange(1,round(prefix*fps)+1)/fps
    cut=max(prefix,duration-2)
    times=np.r_[times,cut+np.arange(1,max(0,round((duration-cut)*fps))+1)/fps]
    labels=[("FR","右前","fr"),("FL","左前","fl"),("RR","右后","rr"),("RL","左后","rl")]
    with subprocess.Popen(cmd,stdin=subprocess.PIPE) as enc,mj.Renderer(m,height=rh,width=rw) as rend:
        for t in times:
            row=rows[int(np.argmin(abs(sample_times-t)))]
            use_row(s,row)
            mj.mj_forward(m,d); rend.update_scene(d,camera=cam,scene_option=opt)
            im=Image.new("RGB",(w,h),"#f6f8f8"); p=ImageDraw.Draw(im)
            text((22,12),f"箱撑起身  ·  {s.outcome}",28,bold=True)
            text((22,55),f"V67 仿真  ·  {s.dims[2]*100:g} cm 固定支撑  ·  {s.origin}",17,"#45646c")
            p.rounded_rectangle((762,20,999,70),radius=9,fill="#d9eae8");text((778,28),f"仿真时间  {t:5.2f} s",22,"#175852",True)
            im.paste(Image.fromarray(rend.render()),(20,98))
            p.rounded_rectangle((753,98,998,542),radius=10,fill="white")
            text((767,117),"箱子法向力",19)
            text((766,148),f"{row['box_normal_N']:.1f} N",28,"#aa5421",True)
            p.line((767,202,982,202),fill="#d5dfde",width=1)
            text((767,218),"足底向上支撑力",19)
            for i,(tag,name,key) in enumerate(labels):
                y=270+i*59; v=row[key+"_foot_load_N"]
                text((767,y),name+" "+tag,17)
                text((895,y),f"{v:5.1f} N",17,"#165d58")
                p.rounded_rectangle((767,y+30,979,y+37),radius=3,fill="#deebe9")
                p.rounded_rectangle((767,y+30,767+max(1,round(212*min(1,max(0,v)/65))),y+37),radius=3,fill="#41827a")
            legend=(f"前 {prefix:g} 秒  /  目标姿态在 {s.case.get('ramp_s',4):g} 秒内平滑过渡" if t<=prefix else
                    f"仿真 {cut:g}–{duration:g} 秒  /  记录末段（已跳过中段）")
            text((22,558),legend,17,"#244d52")
            text((769,559),"所有载荷均为仿真值",14,"#4a676c")
            enc.stdin.write(im.tobytes())
        enc.stdin.close(); status=enc.wait()
        if status: raise RuntimeError(f"ffmpeg exited {status}")

if __name__=="__main__":
    ap=argparse.ArgumentParser()
    for k in ["report","snapshot","output"]: ap.add_argument(k,type=Path)
    ap.add_argument("--mode",default="blend_to_nominal")
    ap.add_argument("--origin-note")
    a=ap.parse_args(); make(a.report,a.snapshot,a.output,a.mode,a.origin_note)
