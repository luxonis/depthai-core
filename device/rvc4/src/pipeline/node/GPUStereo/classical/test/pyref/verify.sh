# Device-side verification against the Python reference (stereo-autoresearch deploy-gpuonly-v2.1).
# Layout on the device (/data/classical-test): bin/classical_test_aarch64, py/ (method.py, minicl.py, native.py,
# method_native_aarch64.so), py640/ (make_pyref640.py output + 640x400 native build), frames*.txt lists,
# out/py_* outputs written by run_py.py beforehand.
cd /data/classical-test
B=./bin/classical_test_aarch64
rm -rf out/cpp_* out/cpp640_*
for m in gpucpu gpuonly; do
  echo "== 1280x800 $m per-frame"; $B run --mode $m --fif 1 --cache cache --list frames.txt --outdir out/cpp_$m >/dev/null && python3 compare.py out/py_$m out/cpp_$m frames.txt
  F=$([ $m = gpucpu ] && echo 3 || echo 2)
  echo "== 1280x800 $m stream fif $F"; $B run --mode $m --fif $F --stream --cache cache --list frames.txt --outdir out/cpp_${m}_s >/dev/null && python3 compare.py out/py_${m}_s out/cpp_${m}_s frames.txt | tail -1
  echo "== 640x400 $m per-frame"; $B run --mode $m --fif 1 --size 640x400 --cache cache --list frames640.txt --outdir out/cpp640_$m >/dev/null && python3 compare.py out/py640_$m out/cpp640_$m frames640.txt | tail -1
done
