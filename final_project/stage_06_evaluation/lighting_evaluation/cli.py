import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid
from .config import ROOT, load_suite
from .processes import alive, atomic_json, signal_owned


def selected_run(run_id):
    if not run_id:
        latest=ROOT/'artifacts/latest.json'
        if not latest.exists(): raise ValueError('No evaluation batch has been started')
        run_id=json.loads(latest.read_text())['run_id']
    if Path(run_id).name!=run_id or run_id in ('.','..'):
        raise ValueError('Use a run ID, not a path')
    run=ROOT/'artifacts/runs'/run_id
    if not (run/'run.json').exists(): raise ValueError('Unknown run ID '+run_id)
    return run


def main():
    parser=argparse.ArgumentParser(description='Headless stage 6A evaluation')
    parser.add_argument('command',choices=['start','status','stop','report'])
    parser.add_argument('--run'); parser.add_argument('--suite'); parser.add_argument('--cases')
    parser.add_argument('--repeats',type=int)
    parser.add_argument('--json',action='store_true',help='Machine-readable status')
    args=parser.parse_args()
    if args.command=='start':
        cfg=load_suite(args.suite,args.cases,args.repeats)
        latest=ROOT/'artifacts/latest.json'
        if latest.exists():
            old=selected_run(None); state=json.loads((old/'run.json').read_text())
            if state['state'] in ('starting','running','stopping') and alive(state['owner']):
                raise ValueError('An evaluation is already running: '+old.name)
        run_id=time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:6]
        run=ROOT/'artifacts/runs'/run_id; run.mkdir(parents=True)
        atomic_json(run/'suite.json',cfg)
        with (run/'batch.log').open('w') as log:
            process=subprocess.Popen([sys.executable,'-s','-m','lighting_evaluation.batch',str(run)],
                stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        end=time.monotonic()+10
        while not (run/'run.json').exists() and time.monotonic()<end and process.poll() is None: time.sleep(.1)
        if not (run/'run.json').exists(): raise RuntimeError('Batch failed to start; inspect '+str(run/'batch.log'))
        state=json.loads((run/'run.json').read_text())
        if state['state']=='refused': raise ValueError(state['error'])
        print(f'后台实验已启动：{run_id}\n实验数：{state["total"]}；不会打开 Gazebo/RViz 窗口。\n结果目录：{run}\n可关闭当前终端；请保持 Windows 和 WSL 运行。')
        return
    run=selected_run(args.run); state=json.loads((run/'run.json').read_text())
    if args.command=='status':
        running=alive(state['owner'])
        if state['state'] in ('starting','running','stopping') and not running: state['state']='interrupted_owner_missing'
        if state.get('current'):
            progress=run/'trials'/state['current']/'progress.json'
            if progress.exists(): state['progress']=json.loads(progress.read_text())
        if args.json:
            print(json.dumps(state,ensure_ascii=False,indent=2))
        else:
            labels={'starting':'启动中','running':'运行中','stopping':'正在停止和清理','completed':'全部完成',
                'completed_with_failures':'已结束，有未通过项目','cancelled':'已取消','failed':'批次异常结束',
                'interrupted_owner_missing':'进程已中断'}
            print(f'批次：{run.name}\n状态：{labels.get(state["state"],state["state"])}\n进度：{state["finished"]}/{state["total"]}；通过 {state["passed"]}，失败 {state["failed"]}，取消 {state.get("cancelled",0)}')
            if state.get('current'): print('当前实验：'+state['current'])
            p=state.get('progress')
            if p: print(f'当前动作：{p["orbit"]}；仿真时间 {p["sim_sec"]:.1f} 秒\n本次实验约占 {p["cpu_core_percent"]/100:.1f} 个逻辑核，进程 RSS 合计 {p["rss_mib"]/1024:.2f} GiB')
            print('报告：'+str(run/'summary.html'))
    elif args.command=='stop':
        if state['state'] not in ('starting','running','stopping') or not alive(state['owner']):
            print('该批实验已结束。'); return
        import psutil
        cmd=psutil.Process(state['owner']['pid']).cmdline()
        if 'lighting_evaluation.batch' not in cmd or str(run) not in cmd:
            raise RuntimeError('Process identity does not match this evaluation')
        signal_owned(state['owner'],signal.SIGTERM)
        print('已请求停止；正在停止本次底盘并清理本次仿真，已有结果会保留。')
    else:
        if state['state'] in ('starting','running','stopping') and alive(state['owner']):
            raise ValueError('The running batch updates its report automatically; regenerate after it finishes')
        from .report import generate
        generate(run,plots=True)
        print(run/'summary.html')


if __name__=='__main__':
    try: main()
    except (ValueError,RuntimeError) as error: print(str(error),file=sys.stderr); raise SystemExit(2)
