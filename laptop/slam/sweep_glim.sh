#!/usr/bin/env bash
# Try GLIM points_time_offset values; report 5 cm wall cells at scan height (fewer = sharper).
N=map_1109_1849; S=$HOME/unicorn_maps/glim_sweep; G=$HOME/glim_mapping
mkdir -p "$S"
for off in "$@"; do
  C=$S/cfg_$off; mkdir -p "$C"; cp "$G"/config/cpu/* "$C"/
  sed -i -E "s/(\"points_time_offset\": *)[-0-9.e]+/\1$off/" "$C/config_ros.json"
  grep points_time_offset "$C/config_ros.json"
  Y=$S/off_$off.yaml
  cat > "$Y" <<Y2
map_name: m_$off
bag_path: $HOME/bags/mapping/$N
out_root: $S
glim_config_dir: $C
use_gpu: false
z_min: 0.05
z_max: 0.3
png_resolution: 0.05
occ_min_pts: 3
dense_z: 0.4
voxel_dense: 0.05
voxel_sparse: 0.25
Y2
  (cd "$G" && sg docker -c "./map.sh $Y") > "$S/run_$off.log" 2>&1; echo "off=$off exit=$?"
done
python3 - "$S" "$@" <<'PY'
import sys, numpy as np
S=sys.argv[1]
for o in sys.argv[2:]:
    p=f'{S}/m_{o}/m_{o}.pcd'
    try:
        d=open(p,'rb').read(); e=d.index(b'DATA binary\n')+12
    except Exception as ex: print(o,'FAILED',ex); continue
    c=np.frombuffer(d,np.float32,offset=e).reshape(-1,4); z=c[:,2]
    h,b=np.histogram(z,bins=np.arange(np.percentile(z,.1),np.percentile(z,99.9),.02)); g=b[np.argmax(h)]+.01
    b2=c[(z>g+.08)&(z<g+.22),:2]; cells=len(np.unique(np.floor(b2/.05),axis=0))
    print(f'offset {o:>7}: wall cells {cells}  band pts {len(b2)}  ground peak frac {h.max()/len(z):.3f}')
PY
echo SWEEP_DONE
