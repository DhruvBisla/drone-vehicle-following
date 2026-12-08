"""Check a pinned team prototype without merging or editing its source.

Run from the repository root after fetching origin/yankang. Only definition
cells and one initial NLP solve run; the notebook installation magic, benchmark
and plotting cells are not executed. This is a compatibility check.
"""
import json, os, time, subprocess
from pathlib import Path
root=Path.cwd()
os.environ['MPLCONFIGDIR']=str(root/'.cache/matplotlib')
os.environ['MPLBACKEND']='Agg'
os.environ.setdefault('XDG_CACHE_HOME',str(root/'.cache'))
source_commit='a9993ae88004c794e77ce2ea2a60341e9f5fad78'
source_file='MEC231A_Final_Project_droneMPC_F26.ipynb'
raw=subprocess.check_output(['git','show',source_commit+':'+source_file],text=True)
reference_dir=root/'outputs/team_reference'
reference_dir.mkdir(parents=True,exist_ok=True)
(reference_dir/source_file).write_text(raw)
nb=json.loads(raw)
ns={}
for idx in [4,6,9,11]:
 exec(compile(''.join(nb['cells'][idx]['source']),f'yankang-notebook-cell-{idx}','exec'),ns)
np=ns['np']; N=20; dt=.1
opti,X,U,ed,ef,ez,x0,pc,vc,yc=ns['build_visual_mpc'](N=N,dt=dt)
p,v,y=ns['generate_car_trajectory'](N+1,dt)
x=np.array([-9.,-1.5,4.,4.,0.,0.,.05])
opti.set_value(x0,x);opti.set_value(pc,p);opti.set_value(vc,v);opti.set_value(yc,y)
xi=np.tile(x[:,None],(1,N+1));xi[:3,:]+=x[3:6,None]*np.arange(N+1)*dt
opti.set_initial(X,xi);opti.set_initial(U,0);opti.set_initial(ed,0);opti.set_initial(ef,0);opti.set_initial(ez,0)
t=time.perf_counter();sol=opti.solve();elapsed=time.perf_counter()-t
result={'kind':'single_initial_NLP_compatibility_check_not_closed_loop_validation','source_branch':'yankang','source_commit':'a9993ae88004c794e77ce2ea2a60341e9f5fad78','horizon_steps':N,'sample_time_s':dt,'return_status':opti.stats()['return_status'],'success':opti.stats()['success'],'elapsed_s':elapsed,'first_input':sol.value(U)[:,0].tolist()}
(root/'outputs/team_reference/single_solve_check.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result,indent=2))
