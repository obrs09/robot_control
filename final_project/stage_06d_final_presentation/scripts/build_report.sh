#!/usr/bin/env bash
set -eo pipefail
stage6d_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
export PYTHONNOUSERSITE=1 MPLBACKEND=Agg
/usr/bin/python3 -s "$stage6d_dir/tools/export_evidence.py"
/usr/bin/python3 -s "$stage6d_dir/tools/make_figures.py"
mkdir -p "$stage6d_dir/artifacts/latex" "$stage6d_dir/output"
cd "$stage6d_dir/report"
latexmk -pdf -interaction=nonstopmode -halt-on-error -outdir=../artifacts/latex main.tex
cp ../artifacts/latex/main.pdf ../output/Mobile_Lighting_Robot_Final_Report.pdf
pdftotext -layout ../output/Mobile_Lighting_Robot_Final_Report.pdf ../artifacts/report_text.txt
echo 'PDF built. Offline page inspection and artifact validation are separate steps.'
