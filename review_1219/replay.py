import sys,pathlib
root=pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0,str(root))
if __name__=='__main__':
    import vo_cap,live_vo_gps
    print(live_vo_gps.__file__)
    vo_cap.rename_photo=lambda folder,name,new:name
    src=root/'flight_analysis_20261219/scripts/replay_fix.py'
    code=src.read_text(encoding='utf-8').replace("photo_obtained/","").replace("OUT = os.path.dirname(HERE) + '/replay_out'", "OUT = SRC + 'review_1219'").replace("vo._process(1","assert gray is not None and gray.shape==(720,1280)\n        vo._process(1")
    exec(compile(code,str(src),'exec'),{'__file__':str(src),'__name__':'__main__'})
