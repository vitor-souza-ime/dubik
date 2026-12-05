import zipfile,sys,pathlib,json,numpy as np,pandas as pd
from scipy.stats import wilcoxon
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
root=pathlib.Path(__file__).resolve().parents[1]; out=root/'analysis'; fig=root/'figures'; z=zipfile.ZipFile(sys.argv[1]); assert z.testzip() is None
print('members',len(z.namelist()))
def read(prefix):
 files=[p for p in z.namelist() if p.startswith(prefix) and p.endswith('.csv')]; print(prefix,len(files)); return pd.concat([pd.read_csv(z.open(p)) for p in files],ignore_index=True)
R=read('instant_r'); C=read('cases_r'); T=read('timing_r'); A=read('adversarial_r'); S=read('trajectory_summary_r'); X=read('trajectory_steps_r'); M=read('manifest_r')
assert len(R)==240000 and len(C)==15000 and len(T)==268800 and len(S)==1500 and len(X)==90000 and len(M)==500
for df,keys in [(C,['id']),(R,['id','method']),(T,['id','method','repeat']),(S,['id','method']),(X,['id','method','step']),(A,['id','method'])]: assert not df.duplicated(keys).any()
assert R.groupby('id').size().eq(16).all() and S.groupby('id').size().eq(10).all() and X.groupby(['id','method']).size().eq(60).all()
assert set(R.id)==set(C.id) and R.flag.gt(0).all() and T.flag.gt(0).all() and X.flag.gt(0).all()
assert R.loc[R.is_cert==1,'cert_pass'].eq(1).all()
print('samples',C.samples.sum(),'attacks',len(A),A.evaluations.sum(),'max',A.max_claim_violation.max(),'geometry',C.geometry_error.max(),'remainder',C.remainder_error.max())
U=R[R.delta>0].copy(); U['gap']=U.oracle_upper-U.bound_progress; U['viol']=U.sample_violation>1e-7
cols={'bound_progress':'mean','sample_progress':'mean','viol':'sum','median_ms':'median','stopped':'sum','gap':'mean','cert_pass':'sum'}
summary=U.groupby('method').agg(cols); summary.to_csv(out/'instant_summary.csv'); print(summary.to_string())
# Sampled directional violation magnitude; conditional mean excludes nonviolating cases.
vm=U.groupby('method').agg(n_cases=('id','size'),violating_cases=('viol','sum'),mean_all_mm_s=('sample_violation',lambda x:1000*x.mean()),max_mm_s=('sample_violation',lambda x:1000*x.max()))
vm['mean_violating_mm_s']=1000*U[U.viol].groupby('method').sample_violation.mean()
vm=vm[['n_cases','violating_cases','mean_all_mm_s','mean_violating_mm_s','max_mm_s']]
vm.to_csv(out/'violation_magnitude.csv'); print(vm.to_string())
traj=S.groupby('method').agg({'rmse_m':'mean','final_error_m':'mean','violating_steps':'sum','certificate_failures':'sum','solver_failures':'sum','median_ms':'median','joint_limit_events':'sum'}); traj.to_csv(out/'trajectory_summary.csv'); print(traj.to_string())
d=U[U.method=='DUBIK']; print('DUBIK all cert',R[R.method=='DUBIK'].cert_pass.sum(),'cut fallback',d.cut_fallbacks.sum(),'kernel',R.kernel_gap.count(),R.kernel_gap.max(),'max cert',d.bound_claim.max(),'zero oracle',((d.stopped==1)&(d.oracle_upper<=1e-8)).sum())
print('by robot',d.groupby('robot').bound_progress.mean()); print('by delta',d.groupby('delta').agg({'bound_progress':'mean','median_ms':'median'})); print('by group',d.groupby('group').bound_progress.mean())
# matched configuration-cluster bootstrap, fixed stratification across robot models
rng=np.random.default_rng(20261205); records=[]
for metric,other in [('bound_progress','global_cert'),('bound_progress','full_partition'),('median_ms','full_partition'),('median_ms','selective_partition')]:
 p=U.pivot(index=['robot','config','id'],columns='method',values=metric); x=(p.DUBIK-p[other]).groupby(level=[0,1]).mean(); y=x.to_numpy(); boot=np.zeros(10000)
 for robot in x.index.get_level_values(0).unique():
  v=x.loc[robot].to_numpy(); boot+=v[rng.integers(0,len(v),(10000,len(v)))].sum(axis=1)/len(y)
 stat=wilcoxon(y); records.append(dict(metric=metric,other=other,n=len(y),mean=y.mean(),lo=np.quantile(boot,.025),hi=np.quantile(boot,.975),p=stat.pvalue))
st=pd.DataFrame(records); order=np.argsort(st.p); adjusted=np.maximum.accumulate(st.p.to_numpy()[order]*(len(st)-np.arange(len(st)))); st['holm']=np.minimum(1,adjusted[np.argsort(order)]);st.to_csv(out/'paired.csv',index=False); print(st.to_string(index=False))
print('paired repeated subset'); print(U[U.repeats>1].groupby('method').median_ms.median())
plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,'pdf.fonttype':42,'figure.dpi':180})
styles={'DUBIK':('#166b73','o','-'),'global_cert':('#636363','s','--'),'full_partition':('#ae5529','^','-.'),'selective_partition':('#5869a7','d',':')}
for lang in ['en','pt']:
 def save(f,name): f.tight_layout(); f.savefig(fig/f'{name}_{lang}.pdf',bbox_inches='tight');plt.close(f)
 f,ax=plt.subplots(figsize=(6.7,3.4));
 for method,(color,marker,ls) in styles.items():
  s=U[U.method==method].groupby('delta').bound_progress.mean()*100; ax.plot(s.index,s.values,label={'DUBIK':'DUBIK','global_cert':'Global','full_partition':'Full' if lang=='en' else 'Integral','selective_partition':'Selective' if lang=='en' else 'Seletiva'}[method],color=color,marker=marker,ls=ls)
 ax.set(xlabel='Joint uncertainty radius (rad)' if lang=='en' else 'Raio da incerteza articular (rad)',ylabel='Certified progress (%)' if lang=='en' else 'Progresso certificado (%)');ax.legend(ncol=2,frameon=False);ax.grid(alpha=.2);save(f,'uncertainty')
 f,ax=plt.subplots(figsize=(6.7,3.4));
 for method,(color,marker,ls) in styles.items():
  s=U[U.method==method].groupby('delta').median_ms.median();ax.plot(s.index,s.values,label={'DUBIK':'DUBIK','global_cert':'Global','full_partition':'Full' if lang=='en' else 'Integral','selective_partition':'Selective' if lang=='en' else 'Seletiva'}[method],color=color,marker=marker,ls=ls)
 ax.set(xlabel='Joint uncertainty radius (rad)' if lang=='en' else 'Raio da incerteza articular (rad)',ylabel='Median time (ms)' if lang=='en' else 'Tempo mediano (ms)');ax.legend(ncol=2,frameon=False);ax.grid(alpha=.2);save(f,'timing')
 # error vs constraint violations, all methods with trajectories; individual trajectory points summarized across equal case counts
 f,ax=plt.subplots(figsize=(6.7,3.8)); order=['pinv','dls','adaptive_dls','SDLS','JPARSE','global_cert','full_partition','selective_partition','vertex_lp','DUBIK']; data=[S[S.method==m].rmse_m*1000 for m in order]; bp=ax.boxplot(data,showfliers=False,patch_artist=True); 
 for i,b in enumerate(bp['boxes']): b.set_facecolor('#78b9bd' if order[i]=='DUBIK' else '#d3d7da')
 ax.set_xticks(range(1,11),['PINV','DLS','ADLS','SDLS','J-PARSE','Global','Full','Selective','Vertex','DUBIK'],rotation=32,ha='right');ax.set_ylabel('Trajectory RMSE (mm)');ax.grid(axis='y',alpha=.2);save(f,'trajectory_rmse')
 # fixed example selected by identifier, not performance
 subset=X[X.id=='r1_rep1_shape2_level2']; f=plt.figure(figsize=(6.3,4.5));ax=f.add_subplot(111,projection='3d');
 def arr(col):return np.array([np.fromstring(v.strip('[]'),sep=' ') for v in col])*1000
 for method,color in [('DUBIK','#166b73'),('dls','#ae5529'),('global_cert','#636363')]:
  a=subset[subset.method==method].sort_values('step'); pos=arr(a.actual_position); ref=arr(a.reference_position); end=S[(S.id==a.id.iloc[0])&(S.method==method)].iloc[0];pos=np.vstack([pos,arr([end.final_position])]);ref=np.vstack([ref,arr([end.final_reference])]);ax.plot(*pos.T,label=method if method!='global_cert' else 'Global',color=color)
 ax.plot(*ref.T,'k--',label='Reference' if lang=='en' else 'Referência');ax.set(xlabel='x (mm)',ylabel='y (mm)',zlabel='z (mm)');ax.legend(frameon=False,fontsize=8);save(f,'trajectory_example')
# compact manifest for MATLAB figure script
for i in range(1,6):
 df=pd.read_csv(z.open(f'manifest_r{i}.csv'));df.to_csv(out/f'manifest_r{i}.csv',index=False)
print('DONE')
