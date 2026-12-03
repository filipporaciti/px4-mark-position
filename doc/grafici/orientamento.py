import pandas as pd

import numpy as np
import matplotlib.pyplot as plt

def compute_rpy(topic_prefix):
    q0 = pd.read_csv('q0.csv')
    q1 = pd.read_csv('q1.csv')
    q2 = pd.read_csv('q2.csv')
    q3 = pd.read_csv('q3.csv')
    
    t_name = f'{topic_prefix}.q[0]'
    x_name = f'{topic_prefix}.q[1]'
    y_name = f'{topic_prefix}.q[2]'
    z_name = f'{topic_prefix}.q[3]'
    
    df0 = q0[q0['topic'] == t_name].sort_values(by='timestamp').drop_duplicates(subset=['timestamp'])
    df1 = q1[q1['topic'] == x_name].sort_values(by='timestamp').drop_duplicates(subset=['timestamp'])
    df2 = q2[q2['topic'] == y_name].sort_values(by='timestamp').drop_duplicates(subset=['timestamp'])
    df3 = q3[q3['topic'] == z_name].sort_values(by='timestamp').drop_duplicates(subset=['timestamp'])
    
    m = df0[['timestamp', 'value']].rename(columns={'value': 'q0'})
    m = pd.merge(m, df1[['timestamp', 'value']].rename(columns={'value': 'q1'}), on='timestamp')
    m = pd.merge(m, df2[['timestamp', 'value']].rename(columns={'value': 'q2'}), on='timestamp')
    m = pd.merge(m, df3[['timestamp', 'value']].rename(columns={'value': 'q3'}), on='timestamp')
    
    t = m['timestamp'].values
    w = m['q0'].values
    x = m['q1'].values
    y = m['q2'].values
    z = m['q3'].values
    
    roll = np.degrees(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    pitch = np.degrees(np.arcsin(np.clip(2 * (w * y - z * x), -1.0, 1.0)))
    yaw = np.degrees(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    
    return t, roll, pitch, yaw

t_att, r_att, p_att, y_att = compute_rpy('vehicle_attitude')
t_vo, r_vo, p_vo, y_vo = compute_rpy('vehicle_visual_odometry')

print("Attitude points:", len(t_att))
print("VO points:", len(t_vo))

fig, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=True)

axes[0].plot(t_att, r_att, color='#1f77b4', lw=1.2, label='vehicle_attitude')
axes[0].plot(t_vo, r_vo, color='#ff7f0e', lw=1.5, linestyle='--', label='vehicle_visual_odometry (MPE)')
axes[0].set_title('Angolo roll')
axes[0].set_xlabel('Tempo [s]')
axes[0].set_ylabel('Roll [°]')
axes[0].grid(True, linestyle='--', alpha=0.7)
axes[0].legend(loc='lower right')

axes[1].plot(t_att, p_att, color='#1f77b4', lw=1.2, label='vehicle_attitude')
axes[1].plot(t_vo, p_vo, color='#ff7f0e', lw=1.5, linestyle='--', label='vehicle_visual_odometry (MPE)')
axes[1].set_title('Angolo pitch')
axes[1].set_xlabel('Tempo [s]')
axes[1].set_ylabel('Pitch [°]')
axes[1].grid(True, linestyle='--', alpha=0.7)
axes[1].legend(loc='lower right')

axes[2].plot(t_att, y_att, color='#1f77b4', lw=1.2, label='vehicle_attitude')
axes[2].plot(t_vo, y_vo, color='#ff7f0e', lw=1.5, linestyle='--', label='vehicle_visual_odometry (MPE)')
axes[2].set_title('Angolo yaw')
axes[2].set_xlabel('Tempo [s]')
axes[2].set_ylabel('Yaw [°]')
axes[2].grid(True, linestyle='--', alpha=0.7)
axes[2].legend(loc='lower right')

plt.tight_layout()
plt.show()