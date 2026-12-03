import pandas as pd
import glob

import matplotlib.pyplot as plt

df_sim = pd.read_csv('real_x.csv')
vo_x = df_sim[df_sim['topic'] == 'vehicle_visual_odometry.position[0]'].sort_values(by='timestamp').drop_duplicates(subset=['timestamp'])
local_x = df_sim[df_sim['topic'] == 'estimator_local_position/0.x'].sort_values(by='timestamp').drop_duplicates(subset=['timestamp'])

df_sim = pd.read_csv('real_y.csv')
vo_y = df_sim[df_sim['topic'] == 'vehicle_visual_odometry.position[1]'].sort_values(by='timestamp').drop_duplicates(subset=['timestamp'])
local_y = df_sim[df_sim['topic'] == 'estimator_local_position/0.y'].sort_values(by='timestamp').drop_duplicates(subset=['timestamp'])

df_sim = pd.read_csv('real_z.csv')
vo_z = df_sim[df_sim['topic'] == 'vehicle_visual_odometry.position[2]'].sort_values(by='timestamp').drop_duplicates(subset=['timestamp'])
local_z = df_sim[df_sim['topic'] == 'estimator_local_position/0.z'].sort_values(by='timestamp').drop_duplicates(subset=['timestamp'])


fig, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=True)

# --- Asse X ---
axes[0].plot(local_x['timestamp'], local_x['value'], color='#1f77b4', lw=1.5, label='estimator_local_position/0.x')
axes[0].plot(vo_x['timestamp'], vo_x['value'], color='#ff7f0e', lw=1.5, linestyle='--', label='vehicle_visual_odometry.position[0]')
axes[0].set_title('Coordinata x')
axes[0].set_ylabel('x [m]')
axes[0].set_xlabel('Tempo [s]')
axes[0].grid(True, linestyle='--', alpha=0.7)
axes[0].legend(loc='upper left')

# --- Asse Y ---
axes[1].plot(local_y['timestamp'], local_y['value'], color='#1f77b4', lw=1.5, label='estimator_local_position/0.y')
axes[1].plot(vo_y['timestamp'], vo_y['value'], color='#ff7f0e', lw=1.5, linestyle='--', label='vehicle_visual_odometry.position[1]')
axes[1].set_title('Coordinata y')
axes[1].set_ylabel('y [m]')
axes[1].set_xlabel('Tempo [s]')
axes[1].grid(True, linestyle='--', alpha=0.7)
axes[1].legend(loc='upper left')

# --- Asse Z ---
axes[2].plot(local_z['timestamp'], local_z['value'], color='#1f77b4', lw=1.5, label='estimator_local_position/0.z')
axes[2].plot(vo_z['timestamp'], vo_z['value'], color='#ff7f0e', lw=1.5, linestyle='--', label='vehicle_visual_odometry.position[2]')
axes[2].set_title('Coordinata z')
axes[2].set_ylabel('z [m]')
axes[2].set_xlabel('Tempo [s]')
axes[2].grid(True, linestyle='--', alpha=0.7)
axes[2].legend()

plt.tight_layout()
plt.show()