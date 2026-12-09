"""Independent NumPy cost decomposition for saved accepted plans.

No controller objective/geometry functions are called. Components include the
terminal multiplier and actual optimized slacks, not minimum-slack estimates.
"""
import numpy as np
from audit_framing_results import rotation_rpy,rotation_yaw,optical_from_body,area_covariance


def components(X,U,car,rate,common,preferred,outer,last,cfg,mode):
    n=U.shape[1];dt=cfg['dt'];s=cfg['tracking_mpc'];w=s['weights'];center=car[:,:3]+[0.,0.,cfg['framing_mpc']['target_height_m']]
    mount=optical_from_body(s['cam_tilt_deg']);fov=np.tan(np.deg2rad([s['fov_h_deg'],s['fov_v_deg']])/2)
    refarea=area_covariance(np.array([0.,0.,s['d_ref']]),mount,guarded=True)
    rho=s['d_ref']*np.cos(np.deg2rad(s['cam_tilt_deg']));height=s['d_ref']*np.sin(np.deg2rad(s['cam_tilt_deg']))
    keys=['position_or_region','relative_velocity','image_center','image_area','image_motion','acceleration','yaw_rate','input_change','common_slack','outer_slack']
    values={k:np.zeros(n) for k in keys}
    def projection(j):
        camera=mount@rotation_rpy(X[7,j],X[8,j],X[6,j]).T
        xyz=camera@(center[j]-X[:3,j]);z=.5*(xyz[2]+np.sqrt(xyz[2]**2+.2**2))+.1
        return xyz[:2]/(z*fov),xyz,camera
    previous_image=projection(0)[0]
    for k in range(n):
        j=k+1;factor=w['terminal'] if j==n else 1.
        if mode=='fixed':
            reference=center[j]+[-rho*np.cos(car[j,6]),-rho*np.sin(car[j,6]),height]
            error=(X[:3,j]-reference)/[2.,2.,1.]
        else:error=preferred[:,k]/[2.,2.,1.,2.,2.,1.]
        ev=X[3:6,j]-car[j,3:6]-rate[j]*np.cross([0.,0.,1.],X[:3,j]-center[j])
        uv,xyz,camera=projection(j)
        values['position_or_region'][k]=factor*w['position']*np.sum(error**2)
        values['relative_velocity'][k]=factor*w['velocity']*np.sum((ev/3.)**2)
        values['image_center'][k]=factor*w['image']*np.sum(uv**2)
        if mode=='region_area':values['image_area'][k]=factor*(area_covariance(xyz,camera@rotation_yaw(car[j,6]),True)/refarea-1.)**2
        values['image_motion'][k]=w['image_motion']*np.sum(((uv-previous_image)/dt)**2);previous_image=uv
        values['acceleration'][k]=w['acceleration']*np.sum((U[:3,k]/3.)**2)
        values['yaw_rate'][k]=w['yaw_rate']*U[3,k]**2
        previous=last if k==0 else U[:,k-1]
        values['input_change'][k]=w['input_change']*np.sum(((U[:,k]-previous)/[10*dt,10*dt,10*dt,3*dt])**2)
        values['common_slack'][k]=w['slack']*(np.sum(common[:,k])+np.sum(common[:,k]**2))
        values['outer_slack'][k]=cfg['framing_mpc']['outer_slack_weight']*(np.sum(outer[:,k])+np.sum(outer[:,k]**2))
    return {k:float(v.sum()) for k,v in values.items()}
