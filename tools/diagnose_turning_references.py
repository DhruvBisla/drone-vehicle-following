"""Read-only old-record kinematics and partial original-objective decomposition."""
import argparse,json,sys
from pathlib import Path
import numpy as np
import audit_framing_results as framing
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'scripts'))
from run_turning_diagnosis import verify


def main():
    parser=argparse.ArgumentParser();parser.add_argument('archive',type=Path);root=parser.parse_args().archive;p=json.loads((root/'protocol.json').read_text());verify(p);rows=[]
    for spec in p['rows'][:3]:
        directory=ROOT/p['baseline_archive']/spec['baseline_path'];a=dict(np.load(directory/'trajectory.npz'));events=json.loads((directory/'decisions.json').read_text());cfg=spec['config'];m=json.loads((directory/'summary.json').read_text())['results'][0]
        beta=np.deg2rad(spec['schedule']['beta_deg']);desired=np.array([-12*np.cos(beta),12*np.sin(beta),12*np.tan(np.deg2rad(25))]);r=a['framing_relative_position'][120:];error=r-desired
        radial=np.array([-np.cos(beta),np.sin(beta),0]);tangent=np.array([np.sin(beta),np.cos(beta),0])
        yaw=a['car'][120:,6];delta_v=a['drone'][120:,3:6]-a['car'][120:,3:6]
        vrel=np.column_stack([np.cos(yaw)*delta_v[:,0]+np.sin(yaw)*delta_v[:,1],-np.sin(yaw)*delta_v[:,0]+np.cos(yaw)*delta_v[:,1],delta_v[:,2]])
        omega=np.gradient(np.unwrap(a['car'][:,6]),cfg['dt'])[120:];expected=omega[:,None]*np.column_stack([-r[:,1],r[:,0],np.zeros(len(r))])
        k=120;X=a['drone_predictions'][k];U=a['control_predictions'][k];car=a['car_predictions'][k];log=events[k]['solver'];ref=log['pattern_reference'];weights=cfg['tracking_mpc']['weights'];dt=cfg['dt'];fov=np.tan(np.deg2rad([70,45])/2);mount=framing.optical_from_body(25)
        image=[]
        for x,c in zip(X.T,car):
            xyz=mount@framing.rotation_rpy(x[7],x[8],x[6]).T@(c[:3]+[0,0,.75]-x[:3]);depth=.5*(xyz[2]+np.sqrt(xyz[2]**2+.2**2))+.1;image.append(xyz[:2]/(depth*fov))
        image=np.array(image);factors=np.ones(cfg['horizon']);factors[-1]=weights['terminal']
        prior=np.column_stack([events[k]['held_input'],U[:,:-1]])
        terms=dict(position=float(weights['position']*np.sum(factors*np.sum(((X[:3,1:].T-np.array(ref['position'])[1:])/[2,2,1])**2,axis=1))),
                   velocity=float(weights['velocity']*np.sum(factors*np.sum(((X[3:6,1:].T-np.array(ref['velocity'])[1:])/3)**2,axis=1))),
                   image=float(weights['image']*np.sum(factors*np.sum(image[1:]**2,axis=1))),image_motion=float(weights['image_motion']*np.sum((np.diff(image,axis=0)/dt)**2)),
                   acceleration=float(weights['acceleration']*np.sum((U[:3]/3)**2)),yaw_rate=float(weights['yaw_rate']*np.sum(U[3]**2)),
                   input_change=float(weights['input_change']*np.sum(((U-prior)/np.array([10*dt]*3+[3*dt])[:,None])**2)))
        outer=np.array(log['prediction_outer_slack_faces_m']);terms['soft_outer']=float(cfg['framing_mpc']['outer_slack_weight']*np.sum(outer+outer**2))
        truth=a['future_car_truth'][k];rho=12;true_ref=truth[:,:3]+np.column_stack([-rho*np.cos(truth[:,6]-beta),-rho*np.sin(truth[:,6]-beta),np.full(len(truth),desired[2]+.75)])
        record=dict(shot=spec['shot'],post_bearing_rmse_deg=m['pattern_metrics']['windows']['post']['bearing_rmse_deg'],
                    post_mean_relative_position=r.mean(axis=0).tolist(),post_mean_radial_tangent_height_error=[float(np.mean(error@radial)),float(np.mean(error@tangent)),float(error[:,2].mean())],
                    post_mean_relative_velocity_car_frame=vrel.mean(axis=0).tolist(),constant_relative_rotation_velocity_rms_residual=float(np.sqrt(np.mean(np.sum((vrel-expected)**2,axis=1)))),
                    omitted_rotating_offset_speed_mps=float(np.mean(abs(omega))*12),
                    car_forecast_endpoint_error_m=float(np.linalg.norm(car[-1,:3]-truth[-1,:3])),shot_reference_endpoint_error_m=float(np.linalg.norm(np.array(ref['position'])[-1]-true_ref[-1])),
                    one_step_drone_position_rmse_m=float(np.sqrt(np.mean(np.sum((a['drone_predictions'][:,:3,1]-a['drone'][1:,:3])**2,axis=1)))),
                    original_forecast_cost_terms_at_12s=terms,cost_scope='Reconstructed terms at saved X/U under original CV forecast. Shared distance/FOV/depth stage slacks were not saved fully, so this is NOT total objective. No hindsight objective substituted.')
        rows.append(record)
    report=dict(rows=rows,scope='Offline truth used only for diagnosis. CV consistently sets forecast yawrate0; missing rotating transport is an information-model assumption, not a chain-rule implementation omission. Stable biased relative geometry and small one-step drone error motivate a forecast-only comparison but do not alone prove a unique cause.')
    (root/'read-only-diagnosis.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2));verify(p)


if __name__=='__main__':main()
