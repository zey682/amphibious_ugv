"""Evaluate recorded free-floating cylinder equilibrium and physical push decay."""
import argparse,csv,hashlib,json,math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def analytical_height(radius,length,displaced_volume,level):
    lower,upper=-radius,radius
    for _ in range(80):
        h=(lower+upper)/2
        volume=length*(radius*radius*math.acos(h/radius)-h*math.sqrt(max(0,radius*radius-h*h)))
        if volume>displaced_volume:lower=h
        else:upper=h
    return level+(lower+upper)/2


def main():
    parser=argparse.ArgumentParser();parser.add_argument('trial');args=parser.parse_args();out=Path(args.trial)
    world=ET.parse(out/'validation.sdf').getroot();raw=[json.loads(line) for line in (out/'hydrostatics.jsonl').read_text().splitlines() if line.strip()];result={'method':'Recorded forces, poses and velocities from free rigid bodies. Gravity and force integration are solved by Gazebo. Analytic horizontal-cylinder submerged-volume equation is an independent static comparison. No pose constraints or resets were used.','bodies':{}}
    plt.rcParams.update({'font.size':10,'axes.grid':True,'grid.alpha':.3,'savefig.dpi':210})
    fig,axes=plt.subplots(3,1,figsize=(10,9),sharex=True,constrained_layout=True)
    for name in sorted(set(row['model'] for row in raw)):
        model=world.find(f"world/model[@name='{name}']");config=model.find("plugin[@name='amphibious::FloatingBodySystem']");radius=float(config.findtext('radius'));length=float(config.findtext('length'));level=float(config.findtext('water_level'));density=float(config.findtext('fluid_density','1000'));rows=[row for row in raw if row['model']==name];t=np.array([row['sim_time_s'] for row in rows]);z=np.array([row['world_position_m'][2] for row in rows]);force=np.array([row['buoyancy_n'] for row in rows]);vx=np.array([row['world_velocity_m_s'][0] for row in rows]);vz=np.array([row['world_velocity_m_s'][2] for row in rows]);mass=rows[-1]['mass_kg'];expected=analytical_height(radius,length,mass/density,level);settled=(t>=8)&(t<=11.8);late=t>=25
        stats={'radius_m':radius,'length_m':length,'actual_mass_kg':mass,'weight_n':mass*9.81,'static_window_s':[8,11.8],'static_mean_buoyancy_n':float(force[settled].mean()),'relative_buoyancy_weight_error':float(abs(force[settled].mean()-mass*9.81)/(mass*9.81)),'static_mean_center_z_m':float(z[settled].mean()),'static_z_std_m':float(z[settled].std()),'analytic_equilibrium_center_z_m':expected,'quadrature_height_difference_m':float(z[settled].mean()-expected),'final_window_s':[25,float(t[-1])],'late_max_abs_vertical_speed_m_s':float(abs(vz[late]).max()),'late_mean_world_vx_m_s':float(vx[late].mean()),'configured_flow_m_s':rows[-1]['water_current_m_s'],'final_pose_m':rows[-1]['world_position_m'],'submerged_fraction':rows[-1]['submerged_fraction']}
        stats['equilibrium_verified']=stats['relative_buoyancy_weight_error']<.02 and stats['late_max_abs_vertical_speed_m_s']<.005 and level-radius<stats['static_mean_center_z_m']<level+radius
        result['bodies'][name]=stats
        axes[0].plot(t,z,label=name);axes[0].axhline(expected,ls='--',lw=.7,alpha=.6)
        axes[1].plot(t,force,label=name);axes[2].plot(t,vx,label=name)
    axes[0].set_ylabel('Cylinder center height (m)');axes[1].set_ylabel('Buoyancy (N)');axes[1].axhline(18*9.81,color='black',ls='--',label='18 kg weight');axes[2].set(xlabel='Simulation time (s)',ylabel='World X speed (m/s)');axes[2].axhline(.01,color='black',ls='--',label='Water current')
    for axis in axes:axis.legend(loc='best')
    for ext in ['png','pdf']:fig.savefig(out/f'buoyancy_balance.{ext}')
    plt.close(fig)
    rows=list(csv.DictReader((out/'push_measurements.csv').open()));col=lambda key:np.array([float(row[key]) for row in rows]);t=col('t_s');vx,vy=col('vx_m_s'),col('vy_m_s');relative=np.hypot(vx-.01,vy);force=col('push_force_y_n');y=col('y_m');pushing=(t>=12)&(t<=13);peak=float(relative[pushing].max());release_index=np.flatnonzero(t>=12.5)[0];late=t>=25;ratio=float(relative[late].max()/peak);start_index=np.argmin(abs(t-12))
    result['physical_push']={'body':'floating_log_0','imposed_world_force_y_n':4,'push_window_s':[12,12.5],'nominal_impulse_n_s':2,'sampled_impulse_n_s':float(np.trapezoid(force,t) if hasattr(np,'trapezoid') else np.trapz(force,t)),'peak_relative_horizontal_speed_m_s':peak,'relative_speed_at_release_m_s':float(relative[release_index]),'late_max_relative_speed_m_s':float(relative[late].max()),'late_to_peak_speed_ratio':ratio,'net_world_y_displacement_after_push_m':float(y[-1]-y[start_index]),'damping_verified':peak>.03 and ratio<.1,'description':'Temporary validation system applies a physical AddWorldForce for 0.5 simulation seconds; no velocity or pose command is used.'}
    fig,axes=plt.subplots(3,1,figsize=(10,8),sharex=True,constrained_layout=True);axes[0].plot(t,force);axes[0].set_ylabel('Applied Y force (N)');axes[1].plot(t,relative);axes[1].set_ylabel('Speed relative to flow (m/s)');axes[2].plot(t,y-y[start_index]);axes[2].set(xlabel='Simulation time (s)',ylabel='Y displacement from t=12 (m)')
    for axis in axes:axis.axvspan(12,12.5,color='orange',alpha=.2)
    for ext in ['png','pdf']:fig.savefig(out/f'physical_push_damping.{ext}')
    plt.close(fig)
    result['passed']=all(row['equilibrium_verified'] for row in result['bodies'].values()) and result['physical_push']['damping_verified'];result['input_sha256']={name:hashlib.sha256((out/name).read_bytes()).hexdigest() for name in ['validation.sdf','hydrostatics.jsonl','push_measurements.csv']};(out/'floating_validation.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))


if __name__=='__main__':main()
