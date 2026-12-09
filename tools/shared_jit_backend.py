"""API binding correction for the frozen exact shared-MX callback candidate.
CasADi option is hess_lag; callback function remains nlp_hess_l. No graph change.
"""
from profile_set_runtime import *
import benchmark_shared_jit as study
import guarded_shared_jit_compile as guarded
import argparse


def attach(c,lib):
    opts=dict(print_time=False,expand=True)
    for option,key in [('grad_f','nlp_grad_f'),('jac_g','nlp_jac_g'),('hess_lag','nlp_hess_l')]:opts[option]=ca.external(key,str(lib))
    c.opti.solver('ipopt',opts,study.ORIGINAL_IPOPT)
    return opts


def amendment(out):
    f=out/'binding-amendment.json'
    data=dict(reason='CasADi option hess_l was rejected before any solver invocation. Correct API option is hess_lag; generated function remains nlp_hess_l. Same exact library/graph/flags/solver settings. Original failed log retained.',source_sha256={str(Path(__file__).relative_to(ROOT)):sha(Path(__file__)),str(Path(guarded.__file__).relative_to(ROOT)):sha(Path(guarded.__file__))},original_protocol_sha256=sha(out/'protocol.json'))
    if f.exists():assert json.loads(f.read_text())==data
    else:dump(f,data)


def validate(out,mode):
    study.verify_all(out);amendment(out);d=out/'build'/mode;lib=d/'callbacks.dylib';compile_record=json.loads((d/'compile-end.json').read_text());assert compile_record['returncode']==0
    base=json.loads((study.PROFILE/'protocol.json').read_text());spec=next(s for s in base['rows'] if s['mode']==mode)
    ref=controller_for(spec['config'],mode);reference,refclosure=study.solver_of(ref)
    candidate=controller_for(spec['config'],mode);attach(candidate,lib);actual,closure=study.solver_of(candidate)
    classes={k:actual.get_function(k).class_name() for k in study.KEYS};assert all(classes[k]=='External' for k in study.KEYS[2:]),classes
    pack=ca.Function('pack',[ref.X,ref.U,ref.slack,ref.region_slack,ref.outer_slack],[ref.opti.x]);records=[]
    for i,trial in enumerate(base['trials']):
        if trial['mode']!=mode or trial['kind']!='warm_frozen' or trial['repeat']!=0:continue
        directory=study.PROFILE/f'trial-{i:02d}';entry=np.load(directory/'entered-0.npz');solution=np.load(directory/'solution.npz');accepted=np.asarray(pack(*[solution[k] for k in ['X','U','common','preferred','outer']])).ravel()
        for point,x in [('x0',entry['x0']),('accepted',accepted)]:
            lm=.1*np.sin(1+np.arange(ref.opti.ng));a,auxa=study.callback_values(reference,x,entry['p'],lm);b,auxb=study.callback_values(actual,x,entry['p'],lm)
            checks=study.check_values(a,b,study.TOLS);aux=study.check_values({k:a[k] for k in ['f','g']},auxb,{k:study.TOLS[k] for k in ['f','g']})
            records.append(dict(case=trial['case'],submission_step=trial['submission_step'],point=point,checks=checks,auxiliary_outputs=aux));dump(d/'preflight-progress.json',records)
    assert len(records)==8
    dump(d/'validated-backend.json',dict(mode=mode,library_sha256=sha(lib),source_sha256=sha(d/'callbacks.c'),points=8,passed=True,actual_solver_callback_classes=classes,records=records,compile_ms=compile_record['elapsed_ms']))
    print('actual solver backend passed',mode,'8 points',flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--phase',choices=['validate','area-compile','benchmark'],required=True);a=p.parse_args();out=a.output.resolve();amendment(out);study.attach=attach
    if a.phase=='validate':validate(out,'region')
    elif a.phase=='area-compile':guarded.execute(out,'region_area',False)
    else:study.benchmark(out)
