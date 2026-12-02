"""Syntetiske konseptfigurer. Ikke sensorvalidering eller autonomikontroller."""
from pathlib import Path
import heapq
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, FancyBboxPatch

OUT = Path(__file__).resolve().parent / 'visuals'
OUT.mkdir(exist_ok=True)
plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 11})

def save(fig, name):
    for ext in ('png', 'svg'):
        fig.savefig(OUT / f'{name}.{ext}', dpi=160, bbox_inches='tight', facecolor='white')
    plt.close(fig)

nx, ny = 40, 24
x, y = np.meshgrid(np.arange(nx) + .5, np.arange(ny) + .5)
def gaussian(cx, cy, sx, sy):
    return np.exp(-.5 * (((x-cx)/sx)**2 + ((y-cy)/sy)**2))

prior = gaussian(29, 15, 6, 4) + .025
posterior = prior * gaussian(31, 14, 2, 1.7)
conflict = .5*gaussian(25, 18, 1.7, 1.5) + .5*gaussian(33, 10, 1.7, 1.5)
maps = [a/a.sum() for a in (prior, posterior, conflict)]
fig, axes = plt.subplots(1, 3, figsize=(15, 4.8))
vmax = max(a.max() for a in maps)
for ax, a, title in zip(axes, maps, ['Før observasjoner\nBred forventning', 'Forenlige observasjoner\nSmalere område', 'Konflikt\nBehold to hypoteser']):
    im = ax.imshow(a, origin='lower', extent=(0,nx,0,ny), cmap='YlOrRd', vmin=0, vmax=vmax)
    ax.add_patch(Rectangle((20,6),18,16, fill=False, ec='#2669aa', lw=1.7, ls='--'))
    ax.plot(9,7,'^',ms=11,color='#126070')
    ax.set(title=title, xlabel='Lokal x (gridceller)', ylabel='Lokal y (gridceller)', xlim=(0,nx), ylim=(0,ny))
    ax.set_xticks(np.arange(0,41,5)); ax.set_yticks(np.arange(0,25,4)); ax.grid(alpha=.15)
fig.colorbar(im, ax=axes.tolist(), shrink=.75, label='Sannsynlighet per celle (sum = 1 i hvert kart)', pad=.02)
fig.suptitle('Sannsynlighetskart for ett mål — syntetisk eksempel', fontsize=16, y=1.02)
fig.text(.08,-.04,'Blå stiplet ramme: forventet oppgavesone. Trekant: estimert AUV-posisjon. Ingen oppmålte dimensjoner.',fontsize=10)
save(fig,'01_sannsynlighet')

# Dijkstra med fire naboer, slik at hindringshjørner ikke kuttes.
blocked = np.zeros((ny,nx), dtype=bool)
blocked[4:19,18:22] = True
solid = np.zeros_like(blocked); solid[6:17,19:21] = True
goal = np.zeros_like(blocked); goal[13:17,32:35] = True
cost = np.full((ny,nx), np.inf); queue=[]
for r,c in np.argwhere(goal):
    cost[r,c]=0; heapq.heappush(queue,(0,int(r),int(c)))
neighbors = [(0,1),(0,-1),(1,0),(-1,0)]
while queue:
    d,r,c=heapq.heappop(queue)
    if d != cost[r,c]: continue
    for dr,dc in neighbors:
        rr,cc=r+dr,c+dc
        if 0<=rr<ny and 0<=cc<nx and not blocked[rr,cc] and d+1<cost[rr,cc]:
            cost[rr,cc]=d+1; heapq.heappush(queue,(d+1,rr,cc))
u=np.zeros_like(cost); v=np.zeros_like(cost)
for r,c in np.argwhere(np.isfinite(cost) & ~goal):
    best=(cost[r,c],0,0)
    for dr,dc in neighbors:
        rr,cc=r+dr,c+dc
        if 0<=rr<ny and 0<=cc<nx and cost[rr,cc]<best[0]: best=(cost[rr,cc],dc,dr)
    u[r,c],v[r,c]=best[1:]
fig, axes=plt.subplots(1,2,figsize=(13,5))
for ax in axes:
    im=ax.imshow(np.ma.masked_invalid(np.where(np.isfinite(cost),cost,np.nan)),origin='lower',extent=(0,nx,0,ny),cmap='viridis_r',alpha=.85)
    ax.add_patch(Rectangle((18,4),4,15,fc='#dfb38e',alpha=.9,label='Sikkerhetsmargin'))
    ax.add_patch(Rectangle((19,6),2,11,fc='#26313b',label='Hindring'))
    ax.add_patch(Rectangle((32,13),3,4,fc='#69d6b3',ec='white',lw=1.5,label='Ankomstområde'))
    ax.plot(7.5,10.5,'^',color='white',mec='black',ms=12)
    ax.set(xlabel='Lokal x (gridceller)',ylabel='Lokal y (gridceller)',xlim=(0,nx),ylim=(0,ny))
axes[0].set_title('Reisekostnad: lavere verdi mot ankomst')
axes[1].set_title('Vektorfelt: følg en farbar nabo med lavere kostnad')
mask=np.zeros_like(blocked); mask[::2,::2]=True
mask &= np.isfinite(cost) & ~goal
axes[1].quiver(x[mask],y[mask],u[mask],v[mask],color='white',angles='xy',scale_units='xy',scale=.85,width=.004)
fig.colorbar(im,ax=axes[0],shrink=.8,label='Antall cellesteg til ankomst')
axes[1].legend(loc='lower right',fontsize=9)
fig.suptitle('Felt beregnet fra reisekostnad — syntetisk 2D-eksempel',fontsize=16)
fig.text(.08,-.02,'Dybde styres separat i dette eksemplet. Pilene er planreferanser; lokal kontroll må fortsatt unngå kollisjon.',fontsize=10)
fig.tight_layout(); save(fig,'02_vektorfelt')

fig,ax=plt.subplots(figsize=(14,8)); ax.set(xlim=(0,14),ylim=(0,9)); ax.axis('off')
def box(cx,cy,text,w=3.8,h=.85,color='#e4eef7'):
    ax.add_patch(FancyBboxPatch((cx-w/2,cy-h/2),w,h,boxstyle='round,pad=.08',fc=color,ec='#456078',lw=1.4))
    ax.text(cx,cy,text,ha='center',va='center',fontsize=11)
def arrow(a,b,label=None):
    ax.annotate('',xy=b,xytext=a,arrowprops={'arrowstyle':'->','color':'#40586a','lw':1.6})
    if label: ax.text((a[0]+b[0])/2+.12,(a[1]+b[1])/2,label,fontsize=9,color='#40586a')
box(3,8,'IMU / DVL / trykk / sonar')
box(10,8,'Vision / sonar: målobservasjoner')
box(3,6.3,'Egenposisjonsfusjon\nPose, fart og usikkerhet')
box(10,6.3,'Målfusjon + forventede soner\nHypoteser og sannsynlighetskart')
arrow((3,7.5),(3,6.85));arrow((10,7.5),(10,6.85))
arrow((5,6.3),(8,6.3))
ax.text(6.5,6.55,'Pose ved måletid\nog usikkerhet',ha='center',fontsize=9,color='#40586a')
box(6.5,4.5,'Oppdragsmodus og navigasjon\nVelg søk/ankomst, beregn felt',w=5,color='#e5f3e8')
arrow((3,5.8),(5,5));arrow((10,5.8),(8,5))
box(6.5,2.9,'Begrens og kontroller kommando\nFart, hindringer, datagyldighet',w=5,color='#fff0d8')
arrow((6.5,4),(6.5,3.45))
box(6.5,1.3,'Regulator / autopilot → thrustere',w=5)
arrow((6.5,2.4),(6.5,1.85))
box(1.7,3.5,'Lokale\nhindringer',w=2.5,h=1,color='#fff0d8');arrow((2.95,3.3),(3.9,2.95))
box(11.7,3.5,'Cockpit\nPlan og status',w=2.5,h=1,color='#eee8f7');arrow((10.45,3.7),(9.1,4.4))
ax.text(7,.15,'Alle observasjoner og beslutninger tidsstemples og logges. Vision korrigerer mål; egenpose har separat ansvar.',ha='center',fontsize=10)
ax.set_title('Kandidatarkitektur — ansvar og datastrøm',fontsize=17,pad=12)
save(fig,'03_arkitektur')
print('Skrev seks figurfiler til',OUT)
