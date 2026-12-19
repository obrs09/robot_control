"""Offline final-package validation. No ROS launch, browser or GUI side effects."""
import argparse
import ast
import hashlib
import json
from pathlib import Path
import re
import subprocess
import zipfile

STAGE = Path(__file__).resolve().parents[1]
PROJECT = STAGE.parent


def read(path):
    return json.loads(path.read_text(encoding='utf-8'))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--package', action='store_true', help='Create the self-contained source ZIP')
    args = parser.parse_args()
    out, artifacts, report = STAGE/'output', STAGE/'artifacts', STAGE/'report'
    checks = {}
    def check(key, value): checks[key] = bool(value)
    metrics = read(out/'results.json')
    check('evidence_audit', metrics['audit']['success'] and all(metrics['audit']['checks'].values()))
    rehearsal = read(artifacts/'rehearsal-final/summary.json')
    check('rehearsal_123_checks', rehearsal['success'] and rehearsal['checks_passed']==rehearsal['checks_total']==123)
    check('rehearsal_no_viewers_and_clean_shutdown', all(t['viewer_free'] and t['headless'] and t['cleaned'] for t in rehearsal['trials']))
    manifest=read(out/'evidence_manifest.json')
    mismatches=[]
    for record in manifest['files']:
        path=PROJECT/record['path']
        if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest()!=record['sha256']:
            mismatches.append(record['path'])
    check('all_evidence_hashes_match', not mismatches)
    for path in (STAGE/'tools').glob('*.py'):
        ast.parse(path.read_text())
        check('python_syntax_'+path.name, True)
    for path in (STAGE/'scripts').glob('*.sh'):
        check('shell_syntax_'+path.name, subprocess.run(['bash','-n',str(path)],capture_output=True).returncode==0)
    log=(artifacts/'latex/main.log').read_text()
    check('no_overfull_boxes', 'Overfull' not in log)
    check('resolved_references', not re.search(r'undefined|Citation.+Warning|There were undefined|Rerun to get', log))
    check('no_latex_errors', not re.search(r'^!|Fatal error',log,re.M))
    pdf=out/'Mobile_Lighting_Robot_Final_Report.pdf'
    info=subprocess.check_output(['pdfinfo',str(pdf)],text=True)
    page_count=int(re.search(r'Pages:\s+(\d+)',info).group(1))
    check('ten_complete_pages', page_count==10)
    text=subprocess.check_output(['pdftotext','-layout',str(pdf),'-'],text=True)
    pages=[p for p in text.split('\f') if p.strip()]
    check('no_empty_or_orphan_pages',len(pages)==page_count and min(map(len,pages))>1000)
    check('core_numbers_present', all(s in text for s in ('11.05','1.45','2.62','0.40','123','373','0.394')))
    check('command_spaces_preserved', 'bash scripts/demo.sh start' in text and 'latexmk -pdf main.tex' in text)
    check('all_four_references_together', all(f'[{i}]' in pages[-1] for i in range(1,5)))
    check('no_placeholder_text', not re.search(r'\bTODO\b|\bTBD\b|\?\?',text))
    for match in re.finditer(r'\]\(([^)]+)\)',(STAGE/'demo/DEMO_GUIDE.md').read_text()):
        target=match.group(1)
        if '://' not in target: check('demo_link_'+target, (STAGE/'demo'/target).exists())
    smoke=PROJECT/'stage_06c_tracking_optimization/artifacts/sessions/20261106-133536-de9265/session.json'
    if smoke.exists():
        state=read(smoke)
        check('demo_wrapper_session_cleaned',state['state']=='stopped' and state['headless'] and state['cleanup_survivors']==[])
        (artifacts/'demo_wrapper_session.json').write_text(json.dumps(state,indent=2)+'\n')
    else: check('demo_wrapper_session_cleaned',False)
    archive=out/'Mobile_Lighting_Robot_LaTeX.zip'
    if args.package:
        with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED) as zipped:
            for path in sorted(report.rglob('*')):
                if path.is_file() and path.suffix in ('.tex','.bib','.pdf','.txt'):
                    zipped.write(path,path.relative_to(report).as_posix())
            for name in ('results.json','tracking_comparison.csv','scenario_results.csv','evidence_manifest.json'):
                zipped.write(out/name,'evidence/'+name)
    if archive.exists():
        with zipfile.ZipFile(archive) as zipped:
            check('source_archive_crc',zipped.testzip() is None)
            names=set(zipped.namelist())
            check('source_archive_complete',all(n in names for n in
                ('main.tex','references.bib','BUILD_README.txt','generated/numbers.tex','figures/robot.pdf')))
            check('source_archive_safe_paths',all(not n.startswith('/') and '..' not in Path(n).parts for n in names))
    value=dict(success=all(checks.values()),checks_passed=sum(checks.values()),checks_total=len(checks),
        pdf_pages=page_count,evidence_files=len(manifest['files']),checks=checks,hash_mismatches=mismatches,
        visual_qa='See visual_review.json for separately recorded page inspection.')
    (artifacts/'artifact_validation.json').write_text(json.dumps(value,indent=2)+'\n')
    print(json.dumps(value,indent=2))
    raise SystemExit(0 if value['success'] else 1)


if __name__=='__main__': main()
