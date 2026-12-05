function [archive,complete] = run_dubik_benchmark(profile,robotId,phase,block,autoOut)
% DUBIK: autonomous independent evaluation. Standalone MATLAB file.
% F5: smoke -> compatibility gate -> full benchmark; resume automatically.
archive=''; complete=false;
if nargin<1, profile='auto'; end
if strcmp(char(profile),'auto')
 [archive,complete]=automatic_run(); return
end
if nargin<5, autoOut=''; end
if nargin<2, robotId=0; end
if nargin<3, phase='both'; end
if nargin<4, block=0; end
profile=char(profile); phase=char(phase);
assert(any(strcmp(profile,{'smoke','full'})) && any(strcmp(phase,{'instant','trajectory','both'})));
assert(ismember(robotId,0:5) && ismember(block,0:5));
assert(block==0 || (strcmp(profile,'full') && strcmp(phase,'instant') && robotId>0),'Blocks: full instant, one robot only');
K=dubik_frozen();
robots={'universalUR5e','frankaEmikaPanda','kinovaGen3','kukaIiwa14','abbIrb120'};
methods={'pinv','dls','adaptive_dls','SDLS','JPARSE','nominal_lp','uniform_affine','box_affine','directional_affine','uniform_cert','box_cert','global_cert','full_partition','selective_partition','vertex_lp','DUBIK'};
trajMethods={'pinv','dls','adaptive_dls','SDLS','JPARSE','global_cert','full_partition','selective_partition','vertex_lp','DUBIK'};
P=struct('cap',.8,'tol',.003,'guard',1e-8,'ct',1e-7,'gap',.01,'dt',.1,'steps',60,'nCfg',100,'nDir',6,'levels',[0 .01 .025 .05 .075],'nInterior',32,'nRepeat',10,'nTrajRep',5,'seed',731029,'sdlsCap',.8,'jparseGamma',.1,'trackingGain',2,'speedCap',.10);
if strcmp(profile,'smoke'), P.nCfg=2; P.nDir=2; P.levels=[0 .025 .075]; P.nInterior=8; P.nRepeat=2; P.nTrajRep=1; P.steps=12; P.seed=184301; end
opts=optimoptions('linprog','Display','none','ConstraintTolerance',1e-9,'OptimalityTolerance',1e-9);
[x,~,flag]=linprog(-1,1,1,[],[],0,1,opts); assert(flag>0 && abs(x-1)<1e-7);
ids=1:5; if robotId>0, ids=robotId; end
ix=1:P.nCfg; if block>0, ix=(block-1)*20+(1:20); end
resumable=~isempty(autoOut);
if resumable, out=autoOut; else
 out=fullfile(fileparts(mfilename('fullpath')),sprintf('DUBIK_%s_%s_r%d_b%d_%s',profile,phase,robotId,block,datestr(now,'yyyymmdd_HHMMSS_FFF')));
end
if ~isfolder(out), mkdir(out); end
csv_preflight(out);
meta=struct('profile',profile,'robot_ids',ids,'phase',phase,'block',block,'config_ids',ix,'parameters',P,'methods',{methods},'trajectory_methods',{trajMethods},'scope','instantaneous translational differential IK; trajectory experiment kinematic only','computer',computer,'matlab_version',version,'joint_limit_policy','model limits, +/-pi for infinite, common velocity scaling','timing_policy','random order, cold construction, repeated subset','trajectory_observation','exact Cartesian position feedback, fixed joint encoder bias, ideal velocity actuator','resumable',resumable);
settings=fullfile(out,'settings.json'); source=fullfile(out,'run_dubik_benchmark.m');
thisSource=[mfilename('fullpath') '.m'];
if isfile(settings)
 assert(strcmp(fileread(settings),jsonencode(meta)),'Checkpoint protocol/environment mismatch. Preserve old workspace and use a new one.');
 assert(isfile(source) && strcmp(fileread(source),fileread(thisSource)),'Checkpoint source mismatch. Preserve old workspace and use a new one.');
else
 assert(isempty(dir(fullfile(out,'*.ok'))),'Checkpoint metadata missing');
 copyfile(thisSource,source);
 writetable(struct2table(ver),fullfile(out,'matlab_products.csv'));
 atomic_text(settings,jsonencode(meta));
end
diary(fullfile(out,'log.txt')); cleanup=onCleanup(@() diary('off')); %#ok<NASGU>
fprintf('SESSION %s | %s | %s\n',datestr(now,31),profile,computer);
status={}; shapes=1:3; trajLevels=1:2;
if strcmp(profile,'smoke'), shapes=2; trajLevels=2; end
for r=ids
 try
  M=model(K,robots{r},r); [Q,groups]=manifest(K,M,P,r);
  manifestFile=fullfile(out,sprintf('manifest_r%d.csv',r));
  check_manifest(manifestFile,Q,groups);
  fprintf('MODEL PASS %s | %s | %d joints\n',robots{r},M.ee,M.n);
  if ~strcmp(phase,'trajectory')
   for c=ix
    key=sprintf('r%d_c%03d',r,c);
    names={['cases_' key '.csv'],['instant_' key '.csv'],['timing_' key '.csv'],['adversarial_' key '.csv']};
    if resumable && checkpoint_ok(out,['instant_' key],names(1:3))
     fprintf('RESUME INSTANT %s %d/%d (saved)\n',robots{r},c,P.nCfg); continue
    end
    clear_unit(out,['instant_' key],names);
    instant(K,M,P,opts,methods,Q(:,c),groups(c),r,c,out);
    check_instant_unit(out,key,P,numel(methods),c);
    if resumable, commit_unit(out,['instant_' key],names); end
    fprintf('INSTANT %s %d/%d\n',robots{r},c,P.nCfg);
   end
  end
  if ~strcmp(phase,'instant')
   for rep=1:P.nTrajRep
    for shape=shapes
     for d=trajLevels
      key=sprintf('r%d_rep%d_shape%d_level%d',r,rep,shape,d);
      names={['trajectory_steps_' key '.csv'],['trajectory_summary_' key '.csv']};
      if resumable && checkpoint_ok(out,['trajectory_' key],names)
       fprintf('RESUME TRAJECTORY %s rep=%d shape=%d level=%d (saved)\n',robots{r},rep,shape,d); continue
      end
      clear_unit(out,['trajectory_' key],names);
      trajectory(K,M,P,opts,trajMethods,Q,r,rep,shape,d,out);
      check_trajectory_unit(out,key,P,numel(trajMethods));
      if resumable, commit_unit(out,['trajectory_' key],names); end
      fprintf('TRAJECTORY %s rep=%d shape=%d level=%d\n',robots{r},rep,shape,d);
     end
    end
   end
  end
  status(end+1,:)={robots{r},'COMPLETE',''}; %#ok<AGROW>
 catch ME
  fprintf(2,'FAILED %s\n%s\n',robots{r},getReport(ME,'extended','hyperlinks','off'));
  status(end+1,:)={robots{r},'FAILED',ME.message}; %#ok<AGROW>
 end
end
writecell([{'robot','status','message'};status],fullfile(out,'status.csv'));
complete=all(strcmp(status(:,2),'COMPLETE'));
diary('off');
if complete, archive=[out '.zip']; else, archive=[out '_partial.zip']; end
pack_results(out,archive);
if complete && isfile([out '_partial.zip']), delete([out '_partial.zip']); end
fprintf('RESULT ZIP: %s | failed robots: %d\n',archive,sum(strcmp(status(:,2),'FAILED')));
end

function [archive,complete]=automatic_run()
% One-click driver: data from smoke and full remain strictly separated.
root=fullfile(fileparts(mfilename('fullpath')),'DUBIK_auto_workspace_csvfix');
if ~isfolder(root), mkdir(root); end
smoke=fullfile(root,'DUBIK_smoke_auto'); full=fullfile(root,'DUBIK_full_auto');
fprintf('DUBIK AUTOMATIC BENCHMARK\nWorkspace: %s\n',root);
fprintf('STAGE 1/2: compatibility smoke test\n');
[archive,ok]=run_dubik_benchmark('smoke',0,'both',0,smoke);
complete=false;
if ~ok
 fprintf(2,'SMOKE INCOMPLETE. Full benchmark not started. See %s\n',archive); return
end
[ok,reason]=smoke_gate(smoke);
if ok, gate='PASS'; else, gate=['FAIL: ' reason]; end
atomic_text(fullfile(smoke,'smoke_gate_status.txt'),gate);
pack_results(smoke,archive);
if ~ok
 fprintf(2,'SMOKE GATE FAILED: %s\nFull benchmark not started. Send %s\n',reason,archive); return
end
fprintf('SMOKE GATE PASS. STAGE 2/2: independent full benchmark\n');
[archive,complete]=run_dubik_benchmark('full',0,'both',0,full);
if complete
 fprintf('AUTOMATIC BENCHMARK COMPLETE. Send this ZIP: %s\n',archive);
else
 fprintf(2,'AUTOMATIC BENCHMARK INCOMPLETE. Preserve workspace and run again to resume. Partial ZIP: %s\n',archive);
end
end

function pack_results(out,archive)
% Write to a temporary ZIP first, preserving any previous archive on failure.
f=dir(fullfile(out,'*')); f=f(~[f.isdir]); f=f(~endsWith({f.name},'.ok'));
f=f(~endsWith({f.name},'.tmp'));
tmp=[out '_packing.zip']; if isfile(tmp), delete(tmp); end
zip(tmp,{f.name},out); movefile(tmp,archive,'f');
end

function [ok,reason]=smoke_gate(out)
ok=false; reason='';
try
 R=read_units(out,'instant_*.csv',{'flag','is_cert','cert_pass','method','repeats','kernel_ref_flag','kernel_gap'});
 T=read_units(out,'timing_*.csv',{'flag'});
 Q=read_units(out,'trajectory_summary_*.csv',{'solver_failures','certificate_failures'});
 S=read_units(out,'trajectory_steps_*.csv',{'flag'});
 C=read_units(out,'cases_*.csv',{'id'}); A=read_units(out,'adversarial_*.csv',{'pass'});
 assert(height(C)==60 && height(R)==960 && height(T)==1120 && height(Q)==50 && height(S)==600 && height(A)==10,'Unexpected smoke row counts');
 assert(all(R.flag>0) && all(T.flag>0) && all(S.flag>0) && all(Q.solver_failures==0),'Smoke solver failures');
 isCert=truth(R.is_cert); assert(sum(isCert)==360 && all(truth(R.cert_pass(isCert))),'Smoke instant certificate failure');
 assert(all(Q.certificate_failures==0) && all(truth(A.pass)),'Smoke trajectory or adversarial certificate failure');
 check=strcmp(string(R.method),'DUBIK') & R.repeats>1;
 assert(sum(check)==10 && all(R.kernel_ref_flag(check)>0) && all(R.kernel_gap(check)<=1e-7),'Smoke kernel equivalence failure');
 ok=true;
catch ME, reason=ME.message;
end
end

function x=truth(x)
x=ismember(lower(string(x)),["1","true"]);
end

function T=read_units(out,pattern,cols)
f=dir(fullfile(out,pattern)); assert(~isempty(f),'Missing files: %s',pattern);
T=table();
for j=1:numel(f)
 x=read_checkpoint(fullfile(out,f(j).name),cols); x=x(:,cols);
 for k=1:numel(cols)
  name=cols{k}; if any(strcmp(name,{'id','method','is_cert','cert_pass','pass'})), x.(name)=string(x.(name)); else, x.(name)=str2double(string(x.(name))); end
 end
 if j==1, T=x; else, T=[T;x]; end %#ok<AGROW>
end
end

function T=read_checkpoint(path,required)
% Read the actual first-line CSV header; never infer header or field types.
fid=fopen(path,'rt'); assert(fid>=0,'Cannot open CSV: %s',path);
header=fgetl(fid); fclose(fid);
assert(ischar(header) && ~isempty(header),'Empty CSV header: %s',path);
if double(header(1))==65279, header=header(2:end); end
names=strtrim(strsplit(header,',','CollapseDelimiters',false));
% writetable emits simple identifiers for these schemas. Strip optional quotes.
names=cellfun(@(x) strrep(x,'"',''),names,'UniformOutput',false);
assert(all(cellfun(@isvarname,names)) && numel(unique(names))==numel(names), ...
 'Invalid CSV header in %s: %s',path,header);
assert(all(ismember(required,names)), ...
 'Missing required CSV column(s) in %s: %s | header: %s', ...
 path,strjoin(setdiff(required,names),', '),header);
opts=delimitedTextImportOptions('NumVariables',numel(names));
opts.Delimiter=',';
opts.VariableNames=names;
opts.VariableNamesLine=0;
opts.DataLines=[2 Inf];
opts.ExtraColumnsRule='error';
opts.EmptyLineRule='skip';
opts.ConsecutiveDelimitersRule='split';
opts.LeadingDelimitersRule='keep';
opts.TrailingDelimitersRule='keep';
opts=setvartype(opts,'string');
T=readtable(path,opts);
assert(isequal(T.Properties.VariableNames,names), ...
 'CSV import renamed columns in %s',path);
end

function csv_preflight(out)
% Test the same writer/reader used by the checkpoint and smoke gate.
[~,stem]=fileparts(tempname(out)); name=[stem '.csv']; path=fullfile(out,name);
S(1)=struct('id','r1_c001','method','DUBIK','repeat',1, ...
 'flag',1,'pass',true,'payload','[1,2;3,4]','error','');
S(2)=struct('id','r1_c002','method','pinv','repeat',2, ...
 'flag',-999,'pass',false,'payload','[5,6]','error','a "quoted", error');
writeout(S,out,name);
try
 T=read_checkpoint(path,{'id','method','repeat','flag','pass','payload','error'});
 assert(height(T)==2 && isequal(T.id,["r1_c001";"r1_c002"]) && ...
  isequal(str2double(T.repeat),[1;2]) && isequal(str2double(T.flag),[1;-999]) && ...
  isequal(truth(T.pass),[true;false]) && T.payload(1)=="[1,2;3,4]" && ...
  strcmp(T.error(2),'a "quoted", error'),'CSV preflight round-trip failed');
catch ME
 fprintf(2,'CSV PREFLIGHT FAILED. Diagnostic CSV: %s\n',path);
 rethrow(ME);
end
delete(path);
fprintf('CSV PREFLIGHT PASS: explicit headers and round-trip\n');
end

function check_manifest(path,Q,groups)
% Compare regenerated configurations on resume instead of silently mixing them.
T=table((1:size(Q,2))',groups',Q','VariableNames',{'config_id','group','q_rad'});
tmp=[path '.tmp']; writetable(T,tmp,'FileType','text','Delimiter',',');
if isfile(path)
 assert(strcmp(fileread(path),fileread(tmp)),'Regenerated manifest differs from saved manifest'); delete(tmp);
else, movefile(tmp,path,'f'); end
end

function atomic_text(path,text)
tmp=[path '.tmp']; fid=fopen(tmp,'w'); assert(fid>=0,'Cannot write checkpoint');
fprintf(fid,'%s',text); code=fclose(fid); assert(code==0,'Cannot close checkpoint'); movefile(tmp,path,'f');
end

function ok=checkpoint_ok(out,key,required)
% A unit is complete only after its expected CSVs were written and checked.
% The marker stores the sizes of all files actually produced by that unit.
ok=false; marker=fullfile(out,['done_' key '.ok']); if ~isfile(marker), return; end
try
 m=jsondecode(fileread(marker)); names=cellstr(string(m.names)); sizes=m.bytes(:);
 assert(numel(names)==numel(sizes) && all(ismember(required,names)));
 for j=1:numel(names)
  f=dir(fullfile(out,names{j})); assert(numel(f)==1 && f.bytes==sizes(j) && f.bytes>0);
 end
 ok=true;
catch, ok=false;
end
end

function clear_unit(out,key,names)
files=[names,{['done_' key '.ok']}];
for j=1:numel(files), path=fullfile(out,files{j}); if isfile(path), delete(path); end, end
end

function commit_unit(out,key,names)
keep={}; bytes=[];
for j=1:numel(names)
 f=dir(fullfile(out,names{j}));
 if ~isempty(f), keep{end+1}=names{j}; bytes(end+1)=f.bytes; end %#ok<AGROW>
end
atomic_text(fullfile(out,['done_' key '.ok']),jsonencode(struct('names',{keep},'bytes',bytes)));
end

function check_instant_unit(out,key,P,nMethods,c)
C=read_checkpoint(fullfile(out,['cases_' key '.csv']),{'id'});
R=read_checkpoint(fullfile(out,['instant_' key '.csv']),{'id','method'});
T=read_checkpoint(fullfile(out,['timing_' key '.csv']),{'id','method','repeat'});
n=P.nDir*numel(P.levels); extra=0;
if mod(c-1,10)==0, extra=(numel(P.levels)-1)*(P.nRepeat-1); end
assert(height(C)==n && height(R)==n*nMethods && height(T)==(n+extra)*nMethods,'Incomplete instant checkpoint');
assert(height(unique(C(:,{'id'})))==height(C) && height(unique(R(:,{'id','method'})))==height(R) && height(unique(T(:,{'id','method','repeat'})))==height(T),'Duplicate instant checkpoint rows');
end

function check_trajectory_unit(out,key,P,nMethods)
S=read_checkpoint(fullfile(out,['trajectory_steps_' key '.csv']),{'id','method','step'});
Q=read_checkpoint(fullfile(out,['trajectory_summary_' key '.csv']),{'id','method'});
assert(height(S)==P.steps*nMethods && height(Q)==nMethods,'Incomplete trajectory checkpoint');
assert(height(unique(S(:,{'id','method','step'})))==height(S) && height(unique(Q(:,{'id','method'})))==height(Q),'Duplicate trajectory checkpoint rows');
end

function M=model(K,name,r)
robot=loadrobot(name,'DataFormat','struct'); h=homeConfiguration(robot); names={h.JointName}; home=[h.JointPosition]'; robot.DataFormat='column';
lo=zeros(numel(home),1); hi=lo; rev=false(size(lo));
for i=1:numel(robot.Bodies)
 jnt=robot.Bodies{i}.Joint; j=find(strcmp(names,jnt.Name)); if isempty(j), continue; end
 lim=jnt.PositionLimits; lo(j)=lim(1); hi(j)=lim(2); rev(j)=strcmp(jnt.Type,'revolute');
end
n=0; ee=''; known={'ft_frame','panda_hand','EndEffector_Link'}; candidates=robot.BodyNames;
if r<=3, candidates=known(r); end
for i=1:numel(candidates)
 G=geometricJacobian(robot,home,candidates{i}); idx=find(vecnorm(G(1:3,:),2,1)>.5);
 if isempty(idx) || ~isequal(idx(:)',1:numel(idx)) || ~all(rev(idx)), continue; end
 if any(abs(G(:,numel(idx)+1:end))>1e-9,'all'), continue; end
 if numel(idx)>=n, n=numel(idx); ee=candidates{i}; end
end
assert(n>=6 && n<=7,'Unsupported serial model'); lo=lo(1:n); hi=hi(1:n); lo(~isfinite(lo))=-pi; hi(~isfinite(hi))=pi;
M=struct('robot',robot,'home',home,'n',n,'ee',ee,'lo',lo,'hi',hi,'name',name);
assert(all(hi-lo>.22)); assert(all(isfinite(K.jac(M,min(max(home(1:n),lo+.11),hi-.11))),'all'));
end

function [Q,groups]=manifest(K,M,P,r)
s=RandStream('mt19937ar','Seed',P.seed+100*r); n=M.n; lo=M.lo+.11; hi=M.hi-.11; home=min(max(M.home(1:n),lo),hi);
N=1200; X=lo+(hi-lo).*rand(s,n,N); X(:,1:400)=min(max(home+.25*randn(s,n,400),lo),hi); X=unique(X','rows','stable')';
if r<=3
 [old,~]=K.fixed_cases(); old=old((r-1)*6+(1:6),1:n)'; keep=true(1,size(X,2));
 for i=1:size(old,2), keep=keep & vecnorm(X-old(:,i))>1e-6; end
 X=X(:,keep);
end
sig=zeros(1,size(X,2)); for i=1:numel(sig), z=svd(K.jac(M,X(:,i))); sig(i)=z(end); end
[~,order]=sort(sig); N=numel(order); assert(N>=400);
if P.nCfg==2, pick=order([1,round(.6*N)]); groups=["low","mid"]; else
 pick=order([round(linspace(1,.1*N,25)),round(linspace(.30*N,.70*N,50)),round(linspace(.85*N,N,25))]); groups=[repmat("low",1,25),repmat("mid",1,50),repmat("high",1,25)];
end
assert(numel(unique(pick))==P.nCfg); Q=X(:,pick);
end

function instant(K,M,P,opts,methods,q,group,r,c,out)
R=struct([]); T=struct([]); C=struct([]); A=struct([]);
[J,a,b]=K.geometry(M,q); [U,S,~]=svd(J,'econ'); n=M.n;
base=RandStream('mt19937ar','Seed',P.seed+100000*r+100*c);
[O,~]=qr(randn(base,3)); D=U'; basis='svd'; if mod(c,2)==0, D=O'; basis='random'; end
shape='all'; scale=ones(n,1);
if mod(c,3)==1, shape='subset'; scale(:)=0; scale(unique([1 2 3 min(5,n)]))=1;
elseif mod(c,3)==2, shape='anisotropic'; scale=.25+.75*rand(base,n,1); end
for t=1:P.nDir
 s=RandStream('mt19937ar','Seed',P.seed+100000*r+100*c+t);
 v=[.018;.014;.011]; axis=ceil(t/2); v(axis)=.075; if mod(t,2)==0, v=-v; end
 w=.08*v/norm(v); % three signed axis-dominant pairs; no zero components
 for d=1:numel(P.levels)
  s=RandStream('mt19937ar','Seed',P.seed+1000000*r+1000*c+10*t+d);
  rad=P.levels(d)*scale; id=sprintf('r%d_c%03d_t%d_d%d',r,c,t,d); root=K.leaf(a,b,D,zeros(n,1),rad);
  corners=vertices(rad); offsets=corners; if any(rad), offsets=[corners,zeros(n,1),rad.*(2*rand(s,n,P.nInterior)-1)]; end
  Y=zeros(3,n,size(offsets,2)); geomErr=0; rem=0;
  for k=1:size(Y,3), o=offsets(:,k); Y(:,:,k)=D*K.jac(M,q+o); geomErr=max(geomErr,max(abs(Y(:,:,k)-D*K.shift(a,b,o)),[],'all')); rem=max(rem,K.remainder(root,Y(:,:,k),o)); end
  assert(max(geomErr,rem)<=P.ct,'Geometry/remainder failure'); [upper,~,of]=K.relax(Y,w,P.cap,P.tol,opts); assert(of>0);
  C=add(C,struct('id',id,'robot',M.name,'config',c,'group',char(group),'task',t,'delta',P.levels(d),'shape',shape,'sigma_min',S(end,end),'q',mat2str(q',16),'basis_type',basis,'D',mat2str(D,16),'w',mat2str(w',16),'rad',mat2str(rad',16),'samples',size(Y,3),'oracle_upper',upper,'geometry_error',geomErr,'remainder_error',rem));
  s=RandStream('mt19937ar','Seed',P.seed+7000000+1000000*r+1000*c+10*t+d);
  reps=1; if mod(c-1,10)==0 && t==1 && d>1, reps=P.nRepeat; end
  % Warm up each method once on repeated timing cases; do not record warmup.
  if reps>1, for j=randperm(s,numel(methods)), safe_solve(K,M,q,D,w,rad,methods{j},P,opts); end, end
  first=cell(1,numel(methods)); times=nan(reps,numel(methods));
  for rep=1:reps
   order=randperm(s,numel(methods));
   for rank=1:numel(order)
    j=order(rank); timer=tic; [u,g,flag,L,tr,msg]=safe_solve(K,M,q,D,w,rad,methods{j},P,opts); ms=1000*toc(timer); times(rep,j)=ms;
    if rep==1, first{j}={u,g,flag,L,tr,msg}; end
    T=add(T,struct('id',id,'method',methods{j},'repeat',rep,'order',rank,'elapsed_ms',ms,'flag',flag,'error',msg));
   end
  end
  for j=1:numel(methods)
   method=methods{j}; tmp=first{j}; u=tmp{1}; g=tmp{2}; flag=tmp{3}; L=tmp{4}; tr=tmp{5}; msg=tmp{6};
   if isempty(L), L=root; end
   z=metrics(K,L,Y,w,u,g,flag,P,root.A); z.error=msg; z.diagnostic_error=''; cert=is_cert(method); z.cert_pass=false; z.local_remainder=nan; z.local_claim=nan;
   if cert && flag>0 && all(isfinite(u))
    try
     [z.local_remainder,z.local_claim,~]=K.local_check(M,q,D,L,Y,offsets,w,u,g,P.tol,P.ct);
     z.cert_pass=max([z.bound_violation;z.bound_claim;z.sample_violation;z.sample_claim;z.local_remainder;z.local_claim;z.joint_violation;-g;g-abs(w)])<=P.ct && z.bound_progress<=upper+1e-6;
    catch ME, z.diagnostic_error=ME.message; end
   end
   z.id=id; z.robot=M.name; z.config=c; z.group=char(group); z.task=t; z.delta=P.levels(d); z.shape=shape; z.method=method; z.is_cert=cert; z.oracle_upper=upper; z.median_ms=median(times(:,j)); z.repeats=reps; z.leaves=numel(L); z.lp_calls=0; z.cut_fallbacks=0; z.u=mat2str(u',16); z.g=mat2str(g',16); z.centers=mat2str([L.center],16); z.radii=mat2str([L.rad],16); z.kernel_gap=nan; z.kernel_ref_flag=nan;
   if strcmp(method,'DUBIK') && reps>1 && flag>0
    try
     [ur,gr,fr]=K.lp(L,w,P.cap,P.tol,P.guard,opts,false); z.kernel_ref_flag=fr;
     if fr>0, z.kernel_gap=abs((1e-4*sum(abs(u))-sum(g))-(1e-4*sum(abs(ur))-sum(gr))); end
    catch ME, z.kernel_ref_flag=-999; z.diagnostic_error=[z.diagnostic_error ' | kernel: ' ME.message]; end
   end
   if ~isempty(tr), z.lp_calls=sum([tr.lp_calls]); z.cut_fallbacks=sum([tr.fallback]); end
   R=add(R,z);
   if strcmp(method,'DUBIK') && any(rad) && mod(c-1,10)==0 && t==1 && flag>0 && all(isfinite([u;g]))
    A=add(A,attack(K,M,q,a,b,D,w,rad,u,g,P,id));
   end
  end
 end
end
writeout(C,out,sprintf('cases_r%d_c%03d.csv',r,c)); writeout(R,out,sprintf('instant_r%d_c%03d.csv',r,c)); writeout(T,out,sprintf('timing_r%d_c%03d.csv',r,c)); writeout(A,out,sprintf('adversarial_r%d_c%03d.csv',r,c));
end

function [u,g,flag,L,tr,msg]=safe_solve(K,M,q,D,w,rad,method,P,opts)
msg='';
try
 [u,g,flag,L,tr]=solve(K,M,q,D,w,rad,method,P,opts);
 if flag>0 && any(~isfinite(u)), error('Nonfinite command'); end
catch ME, u=nan(M.n,1); g=nan(3,1); flag=-999; L=[]; tr=[]; msg=ME.message; end
end

function [u,g,flag,L,tr]=solve(K,M,q,D,w,rad,method,P,opts)
L=[]; tr=[]; g=nan(3,1); flag=1;
if any(strcmp(method,{'pinv','dls','adaptive_dls','SDLS','JPARSE','nominal_lp'}))
 A=D*K.jac(M,q); n=size(A,2);
 if strcmp(method,'SDLS'), u=sdls(A,w,P.sdlsCap); return; end
 if strcmp(method,'JPARSE'), u=jparse(A,w,P.jparseGamma); u=clip(u,P.cap); return; end
 L=struct('A',A,'B',zeros(3,n),'E',zeros(3,n,n)); [u,g,flag]=K.baseline(method,L,w,P.cap,P.tol,P.guard,opts); L=[]; return
end
[~,a,b]=K.geometry(M,q);
if strcmp(method,'vertex_lp')
 V=vertices(rad); Y=zeros(3,M.n,size(V,2)); for k=1:size(V,2), Y(:,:,k)=D*K.shift(a,b,V(:,k)); end
 [~,u,flag]=K.relax(Y,w,P.cap,P.tol,opts); if flag>0, g=min(abs(w),min(sign(w).*(reshape(pagemtimes(Y,u),3,[])),[],2)); end; return
end
root=K.leaf(a,b,D,zeros(M.n,1),rad); L=root;
if any(strcmp(method,{'DUBIK','full_partition','selective_partition'}))
 [u,g,flag,L,tr,~]=K.controller(a,b,D,root,w,P.cap,P.tol,P.guard,P.ct,P.gap,opts,~strcmp(method,'full_partition'),strcmp(method,'DUBIK'));
else
 [u,g,flag]=K.baseline(method,root,w,P.cap,P.tol,P.guard,opts);
end
end

function u=sdls(A,w,cap)
% Buss & Kim, section 4, single position end-effector, velocity adaptation.
[U,S,V]=svd(A,'econ'); s=diag(S); u=zeros(size(A,2),1); rho=vecnorm(A,2,1);
for i=1:numel(s)
 if s(i)<=max(size(A))*eps(max(s)), continue; end
 M=sum(rho.*abs(V(:,i)'))/s(i); gamma=cap*min(1,1/max(M,eps));
 u=u+clip(V(:,i)*(U(:,i)'*w/s(i)),gamma);
end
u=clip(u,cap);
end

function u=jparse(A,w,gamma)
% Translational J-PARSE, default unit singular-direction gain.
[U,S,V]=svd(A,'econ'); s=diag(S); threshold=gamma*max(s);
if threshold<=eps, u=zeros(size(A,2),1); return; end
k=1./max(s,threshold); low=s<=threshold; k(low)=s(low)/threshold^2;
u=V*(k.*(U'*w));
end
function u=clip(u,cap), u=u/max(1,max(abs(u))/max(cap,realmin)); end
function V=vertices(rad)
n=numel(rad); i=find(rad>0); V=zeros(n,2^numel(i)); if isempty(i), return; end
V(i,:)=rad(i).*(2*(dec2bin(0:2^numel(i)-1,numel(i))'-'0')-1);
end
function tf=is_cert(method), tf=contains(method,'cert')||any(strcmp(method,{'DUBIK','full_partition','selective_partition'})); end
function z=metrics(K,L,Y,w,u,g,flag,P,A0)
z=struct('flag',flag,'bound_progress',nan,'claimed_progress',nan,'sample_progress',nan,'nominal_error',nan,'sample_error',nan,'bound_error',nan,'sample_violation',nan,'sample_claim',nan,'bound_violation',nan,'bound_claim',nan,'joint_violation',nan,'stopped',false);
if flag<=0 || any(~isfinite(u)), return; end
[lo,hi,err]=K.bounds(L,w,u); y=reshape(pagemtimes(Y,u),3,[]); v=sign(w).*y; sl=min(v,[],2); sh=max(v,[],2);
z.bound_progress=K.progress(lo,w); z.sample_progress=K.progress(sl,w); z.nominal_error=norm(A0*u-w); z.sample_error=max(vecnorm(y-w)); z.bound_error=err;
z.sample_violation=max([0;-sl;sh-abs(w)-P.tol]); z.bound_violation=max([0;-lo;hi-abs(w)-P.tol]); z.joint_violation=max([0;abs(u)-P.cap]); z.stopped=norm(u)<=1e-8;
if all(isfinite(g)), z.claimed_progress=sum(g)/sum(abs(w)); z.sample_claim=max([0;g-sl;sh-abs(w)-P.tol]); z.bound_claim=max([0;g-lo;hi-abs(w)-P.tol]); end
end

function z=attack(K,M,q,a,b,D,w,rad,u,g,P,id)
% Deterministic coordinate maximization of six signed constraint violations.
worst=-inf; evaluations=0; at=zeros(M.n,1);
for k=1:6
 d=zeros(M.n,1); best=objective(K,a,b,D,w,u,g,P,d,k);
 for sweep=1:3
  for j=find(rad(:)'>0)
   for v=[-1 -.5 0 .5 1]
    x=d; x(j)=v*rad(j); score=objective(K,a,b,D,w,u,g,P,x,k); evaluations=evaluations+1;
    if score>best, d=x; best=score; end
   end
  end
 end
 y=sign(w).*(D*K.jac(M,q+d)*u); value=max([g-y;y-abs(w)-P.tol]);
 if value>worst, worst=value; at=d; end
end
z=struct('id',id,'method','DUBIK','max_claim_violation',max(0,worst),'evaluations',evaluations,'offset',mat2str(at',16),'pass',worst<=P.ct);
end
function z=objective(K,a,b,D,w,u,g,P,d,k)
y=sign(w).*(D*K.shift(a,b,d)*u); f=[g-y;y-abs(w)-P.tol]; z=f(k);
end

function trajectory(K,M,P,opts,methods,Q,r,rep,shape,level,out)
% Reachable reference via FK of a joint path. Same fixed encoder bias for all methods.
s=RandStream('mt19937ar','Seed',P.seed+800000+10000*r+100*rep+10*shape);
n=M.n; delta=[.025 .075]; rad=delta(level)*ones(n,1); bias=rad.*(2*rand(s,n,1)-1);
c=1+mod((rep-1)*17+(shape-1)*9,P.nCfg); q0=Q(:,c); margin=min(q0-M.lo,M.hi-q0)-max(delta)-.01; amp=min(.16,max(0,margin));
A=amp.*(2*rand(s,n,1)-1); B=amp.*(2*rand(s,n,1)-1); A=.5*A; B=.5*B;
[~,~,p0]=K.jac(M,q0); %#ok<ASGLU>
[O,~]=qr(randn(s,3)); D=O'; N=P.steps; T=P.dt*N; refs=zeros(3,N+1);
for k=0:N
 x=k/N;
 switch shape, case 1, qr0=q0+A*(3*x^2-2*x^3); case 2, qr0=q0+A*sin(2*pi*x)+B*(1-cos(2*pi*x))/2; otherwise, qr0=q0+A*sin(2*pi*x)+B*sin(4*pi*x); end
 [~,~,pk]=K.jac(M,qr0); refs(:,k+1)=pk;
end
id=sprintf('r%d_rep%d_shape%d_level%d',r,rep,shape,level); R=struct([]); C=struct([]);
for j=randperm(s,numel(methods))
 method=methods{j}; q=q0; fail=0; errors=nan(N+1,1); lat=nan(N,1); stopped=0; violations=0; certFails=0; limitEvents=0; maxStep=0;
 for k=1:N
  [Jtrue,~,p]=K.jac(M,q+bias); errors(k)=norm(p-refs(:,k));
  w=D*((refs(:,k+1)-refs(:,k))/P.dt+P.trackingGain*(refs(:,k)-p)); w=w/max(1,norm(w)/P.speedCap);
  % Avoid zero sign in frozen directional constraints. Explicitly log floor.
  old=w; tiny=abs(w)<1e-10; w(tiny)=1e-10; floorChange=norm(w-old);
  timer=tic; [u,g,flag,L,~,msg]=safe_solve(K,M,q,D,w,rad,method,P,opts);
  if flag<=0 || any(~isfinite(u)), fail=fail+1; u=zeros(n,1); g=nan(3,1); end
  % Common scalar safety wrapper: preserve directional certificate under scaling.
  roomHi=M.hi-rad-q; roomLo=q-M.lo-rad; factors=1;
  if any(u>0), factors=[factors;roomHi(u>0)./(P.dt*u(u>0))]; end
  if any(u<0), factors=[factors;roomLo(u<0)./(-P.dt*u(u<0))]; end
  alpha=max(0,min(factors)); if alpha<1-1e-10, limitEvents=limitEvents+1; end
  u=alpha*u; g=alpha*g; lat(k)=1000*toc(timer);
  v=sign(w).*(D*Jtrue*u); viol=max([0;-v;v-abs(w)-P.tol]); claim=nan; bound=nan; cert=is_cert(method);
  if all(isfinite(g)), claim=max([0;g-v;v-abs(w)-P.tol]); end
  if cert && flag>0, [lo,hi]=K.bounds(L,w,u); bound=max([0;g-lo;hi-abs(w)-P.tol;abs(u)-P.cap;-g;g-abs(w)]); if max([bound,claim])>P.ct, certFails=certFails+1; end; elseif cert, certFails=certFails+1; end
  q=q+P.dt*u; maxStep=max(maxStep,max(abs(u))); stopped=stopped+(norm(u)<=1e-8); violations=violations+(viol>P.ct);
  assert(all(q>=M.lo+rad-1e-8 & q<=M.hi-rad+1e-8),'Joint envelope violated');
  R=add(R,struct('id',id,'method',method,'step',k,'time_s',(k-1)*P.dt,'error_m',errors(k),'latency_ms',lat(k),'flag',flag,'error',msg,'violation',viol,'claim_violation',claim,'bound_claim_violation',bound,'joint_scale',alpha,'target_floor_change',floorChange,'stopped',norm(u)<=1e-8,'actual_position',mat2str(p',16),'reference_position',mat2str(refs(:,k)',16),'command',mat2str(u',16),'q_nominal_next',mat2str(q',16),'w',mat2str(w',16),'g',mat2str(g',16)));
 end
 [~,~,p]=K.jac(M,q+bias); errors(end)=norm(p-refs(:,end));
 C=add(C,struct('id',id,'robot',M.name,'method',method,'shape',shape,'rep',rep,'delta',delta(level),'steps',N,'duration_s',T,'rmse_m',sqrt(mean(errors.^2)),'final_error_m',errors(end),'max_error_m',max(errors),'median_ms',median(lat),'stopped_steps',stopped,'violating_steps',violations,'certificate_failures',certFails,'solver_failures',fail,'joint_limit_events',limitEvents,'max_joint_speed',maxStep,'config',c,'q0',mat2str(q0',16),'bias',mat2str(bias',16),'D',mat2str(D,16),'path_A',mat2str(A',16),'path_B',mat2str(B',16),'final_position',mat2str(p',16),'final_reference',mat2str(refs(:,end)',16)));
end
writeout(R,out,['trajectory_steps_' id '.csv']); writeout(C,out,['trajectory_summary_' id '.csv']);
end
function S=add(S,x), if isempty(S), S=x; else, S(end+1)=x; end, end
function writeout(S,out,name)
if isempty(S), return; end
T=struct2table(S(:));
assert(isequal(T.Properties.VariableNames,fieldnames(S)'), 'Unexpected export schema');
path=fullfile(out,name); tmp=[path '.tmp'];
writetable(T,tmp,'FileType','text','Delimiter',',','WriteVariableNames',true);
movefile(tmp,path,'f');
end

function K=dubik_frozen()
% Gateway to unchanged local functions from the executed pilot.
K=struct('jac',@jac,'geometry',@geometry,'shift',@shift,'leaf',@leaf, ...
 'remainder',@remainder,'bounds',@bounds,'progress',@progress, ...
 'baseline',@baseline,'lp',@lp,'relax',@relax,'controller',@controller, ...
 'local_check',@local_check,'fixed_cases',@fixed_cases);
end

function [J,G,p]=jac(M,q)

f=M.home;
f(1:M.n)=q;

G=geometricJacobian(M.robot,f,M.ee);

assert(all(abs(G(:,M.n+1:end))<1e-9,'all'), ...
    'Unexpected active joint');

G=G(:,1:M.n);
J=G(4:6,:);

if nargout>2
    T=getTransform(M.robot,f,M.ee);
    p=T(1:3,4);
end

end

%% Nominal geometry

function [J,a,b]=geometry(M,q)

[J,G,p]=jac(M,q);

a=G(1:3,:);

assert(max(abs(vecnorm(a)-1))<1e-8);

o=p+cross(a,J,1);
b=diff([o,p],1,2);

end

%% Skew-symmetric matrix

function K=skew(x)

K=[0 -x(3) x(2);
   x(3) 0 -x(1);
   -x(2) x(1) 0];

end

%% Fast geometry transformation

function [J,aa,bb]=shift(a,b,d)

n=numel(d);
P=eye(3);

aa=zeros(3,n);
bb=aa;

for j=1:n

 K=skew(a(:,j));

 aa(:,j)=P*a(:,j);

 P=P*(eye(3)+sin(d(j))*K+ ...
     (1-cos(d(j)))*(K*K));

 bb(:,j)=P*b(:,j);

end

suffix=fliplr(cumsum(fliplr(bb),2));

J=cross(aa,suffix,1);

if nargout>1
    p=sum(bb,2);
    bb=diff([p+cross(aa,J,1),p],1,2);
end

end

%% Certified uncertainty region

function L=leaf(a,b,D,c,r)

[J,a,b]=shift(a,b,c);

n=numel(r);

K=zeros(3,3,n);
F=zeros(3,n,n);
A2=zeros(3*n,n*n);

suf=fliplr(cumsum(fliplr(b),2));

for j=1:n
    K(:,:,j)=skew(a(:,j));
end

% Symmetric analytical derivatives.

for i=1:n
 for j=i:n

  f=D*K(:,:,i)*K(:,:,j)*suf(:,j);

  F(:,i,j)=f;
  F(:,j,i)=f;

  for k=j:n

   h=abs(D*K(:,:,i)*K(:,:,j)*K(:,:,k)*suf(:,k));

   ix=[i j k;
       i k j;
       j i k;
       j k i;
       k i j;
       k j i];

   for p=1:6
       a1=ix(p,1);
       a2=ix(p,2);
       a3=ix(p,3);

       A2(3*a1-2:3*a1,a2+(a3-1)*n)=h;
   end

  end
 end
end

E=F.*reshape(r,1,1,n);

lens=vecnorm(b);
B=radbound(A2,lens,r);

score=zeros(n,1);

for j=find(r(:)'>0)

 h=r;
 h(j)=h(j)/2;

 B2=radbound(A2,lens,h);

 score(j)=sum(max(0,B-B2),'all');

end

L=struct('center',c,'rad',r, ...
    'A',D*J,'E',E,'B',B,'score',score);

end

%% Taylor remainder bound

function B=radbound(A2,lens,r)

n=numel(r);

Q=reshape(.5*A2*reshape(r*r',[],1),3,n);

C=fliplr(cumsum(fliplr( ...
    lens.*cumsum(r').^3/6)));

B=Q+ones(3,1)*C;

if any(r)
    B=B+1e-12;
end

end

%% Validate Taylor remainder

function v=remainder(L,Y,d)

af=L.A;
x=d-L.center;

for k=find(L.rad(:)'>0)

 af=af+x(k)/L.rad(k)*L.E(:,:,k);

end

v=max(0,max(abs(Y-af)-L.B,[],'all'));

end

%% Certified directional bounds

function [lo,hi,err]=bounds(L,w,u)

lo=inf(3,1);
hi=-lo;
err=0;

for j=1:numel(L)

 rho=L(j).B*abs(u);

 for k=1:numel(u)
     rho=rho+abs(L(j).E(:,:,k)*u);
 end

 z=sign(w).*(L(j).A*u);

 lo=min(lo,z-rho);
 hi=max(hi,z+rho);

 err=max(err,norm(abs(z-abs(w))+rho));

end

end

%% Directional progress metric

function P=progress(lo,w)

P=sum(min(lo,abs(w)))/sum(abs(w));

end

%% Baseline algorithms

function [u,g,flag]=baseline(method,L,w,cap,tol,guard,opts)

A=L.A;
n=size(A,2);

g=nan(3,1);
flag=1;

switch method

 case 'pinv'

    u=pinv(A)*w;

 case 'dls'

    u=A'*((A*A'+.03^2*eye(3))\w);

 case 'adaptive_dls'

    s=svd(A);

    lam=max(1e-6,.08*sqrt(max(0,1-(s(end)/.10)^2)));

    u=A'*((A*A'+lam^2*eye(3))\w);

 otherwise

    cert=contains(method,'cert');
    box=contains(method,'box');
    uniform=contains(method,'uniform');

    if ~cert
        L.B=zeros(3,n);
        guard=0;
    end

    if box

        L.B=repmat(max(L.B,[],1)+ ...
            sum(reshape(max(abs(L.E),[],1),n,n),2)',3,1);

        L.E=zeros(size(L.E));

    end

    if strcmp(method,'nominal_lp')
        L.E=zeros(size(L.E));
    end

    [u,g,flag]=lp(L,w,cap,tol,guard,opts,uniform);

    return

end

u=u/max(1,max(abs(u))/cap);

end

%% Full epigraph linear programming formulation

function [u,g,flag]=lp(L,w,cap,tol,guard,opts,uniform)

n=size(L(1).A,2);
m=n;
ell=numel(L);

iu=1:n;
ip=n+(1:n);
ig=2*n+(1:3);

N=2*n+3+3*m*ell+uniform;

C=spalloc( ...
    2*n+ell*(6*m+6),N, ...
    4*n+ell*3*(2*m*(n+1)+2*(2*n+m+1)));

rhs=zeros(size(C,1),1);
k=0;

for j=1:n

 k=k+1;
 C(k,iu(j))=1;
 C(k,ip(j))=-1;

 k=k+1;
 C(k,iu(j))=-1;
 C(k,ip(j))=-1;

end

for j=1:ell

 iz=reshape(2*n+3+(j-1)*3*m+(1:3*m),3,m);

 for i=1:3

  for h=1:m

   k=k+1;
   C(k,iu)=L(j).E(i,:,h);
   C(k,iz(i,h))=-1;

   k=k+1;
   C(k,iu)=-L(j).E(i,:,h);
   C(k,iz(i,h))=-1;

  end

  k=k+1;
  C(k,iu)=-sign(w(i))*L(j).A(i,:);
  C(k,ip)=L(j).B(i,:);
  C(k,iz(i,:))=1;
  C(k,ig(i))=1;

  k=k+1;
  C(k,iu)=sign(w(i))*L(j).A(i,:);
  C(k,ip)=L(j).B(i,:);
  C(k,iz(i,:))=1;

  rhs(k)=abs(w(i))+tol-guard;

 end
end

lb=zeros(N,1);
ub=inf(N,1);

lb(iu)=-cap;
ub(iu)=cap;
ub(ip)=cap;
ub(ig)=abs(w);

Eq=[];
eq=[];

if uniform

 Eq=zeros(3,N);
 Eq(:,ig)=eye(3);
 Eq(:,N)=-abs(w);

 eq=zeros(3,1);
 ub(N)=1;

end

f=zeros(N,1);
f(ig)=-1;
f(ip)=1e-4;

[x,~,flag]=linprog(f,C,rhs,Eq,eq,lb,ub,opts);

u=nan(n,1);
g=nan(3,1);

if flag>0 && ~isempty(x)
    u=x(iu);
    g=x(ig);
end

end

%% DUBIK incremental constraint generation

function [u,g,flag,I]=cut_lp(L,w,cap,tol,guard,opts,probe)

% Exact finite separation of the affine support function.
% Master variables: u, p>=abs(u), g.
% No leaf-specific epigraph variables.

n=numel(probe);
N=2*n+3;
ell=numel(L);
M=3*ell;

A=zeros(M,n);
B=A;
E=zeros(M,n,n);

for j=1:ell

 ix=3*j-2:3*j;

 A(ix,:)=sign(w).*L(j).A;
 B(ix,:)=L(j).B;
 E(ix,:,:)=L(j).E;

end

G=repmat(eye(3),ell,1);

limit=repmat(abs(w)+tol-guard,ell,1);

C=[eye(n),-eye(n),zeros(n,3);
   -eye(n),-eye(n),zeros(n,3)];

rhs=zeros(2*n,1);

lb=[-cap*ones(n,1);
    zeros(n+3,1)];

ub=[cap*ones(2*n,1);
    abs(w)];

f=[zeros(n,1);
   1e-4*ones(n,1);
   -ones(3,1)];

I=struct('lp_calls',0, ...
    'cut_calls',0, ...
    'fallback',0, ...
    'peak_rows',size(C,1), ...
    'peak_vars',N, ...
    'cut_rows',0);

W=reshape(permute(E,[1 3 2]),M*n,n);

idx=(1:M)';
u=probe;
g=zeros(3,1);
flag=-99;

for it=1:4

 % Maximize the affine error over each uncertainty box.

 V=reshape(W*u,M,n);

 S=sign(V);
 S(S==0)=1;

 F=zeros(M,n);

 for k=1:n
     F=F+S(:,k).*E(:,:,k);
 end

 if it>1

  rho=sum(abs(V),2)+B*p;
  z=A*u;

  idx=find(max(G*g-z+rho,z+rho-limit)>5e-9);

  if isempty(idx)
      break
  end

 end

 % Generate the required signed support inequalities.

 C=[C;
    F(idx,:)-A(idx,:),B(idx,:),G(idx,:);
    F(idx,:)+A(idx,:),B(idx,:),zeros(numel(idx),3)]; %#ok<AGROW>

 rhs=[rhs;
      zeros(numel(idx),1);
      limit(idx)]; %#ok<AGROW>

 I.cut_rows=I.cut_rows+2*numel(idx);
 I.peak_rows=max(I.peak_rows,size(C,1));

 [x,~,flag]=linprog(f,C,rhs,[],[],lb,ub,opts);

 I.lp_calls=I.lp_calls+1;
 I.cut_calls=I.cut_calls+1;

 if flag<=0 || isempty(x) || any(~isfinite(x))
     break
 end

 u=x(1:n);
 p=x(n+1:2*n);
 g=x(2*n+1:end);

 [lo,hi]=bounds(L,w,u);

 % Verify the candidate against ALL uncertainty regions.

 V=reshape(W*u,M,n);

 rho=sum(abs(V),2)+B*p;
 z=A*u;

 violation=max([0;
     G*g-z+rho;
     z+rho-limit;
     abs(u)-p;
     abs(u)-cap;
     -g;
     g-abs(w);
     g-lo;
     hi-abs(w)-tol]);

 if violation<=5e-9
     return
 end

end

% Automatic fallback to the full exact epigraph formulation.

[u,g,flag]=lp(L,w,cap,tol,guard,opts,false);

I.lp_calls=I.lp_calls+1;
I.fallback=1;

I.peak_rows=max(I.peak_rows,2*n+ell*(6*n+6));
I.peak_vars=max(I.peak_vars,2*n+3+3*n*ell);

end

%% Optimistic upper bound from exact sampled Jacobians

function [upper,u,flag]=relax(Y,w,cap,tol,opts)

n=size(Y,2);
m=size(Y,3);

A=zeros(6*m,n+3);
b=zeros(6*m,1);

for j=1:m

 Z=sign(w).*Y(:,:,j);

 k=6*(j-1);

 A(k+(1:3),:)=[-Z,eye(3)];

 A(k+(4:6),:)=[Z,zeros(3)];

 b(k+(4:6))=abs(w)+tol;

end

[x,~,flag]=linprog( ...
    [zeros(n,1);-ones(3,1)], ...
    A,b,[],[], ...
    [-cap*ones(n,1);zeros(3,1)], ...
    [cap*ones(n,1);abs(w)],opts);

upper=nan;
u=nan(n,1);

if flag>0 && ~isempty(x)

 u=x(1:n);
 upper=sum(x(n+1:end))/sum(abs(w));

end

end

%% DUBIK main certified controller

function [u,g,flag,used,T,upper]=controller( ...
    a,b,D,root,w,cap,tol,guard,ct,gapGoal, ...
    opts,selective,incremental)

work=root;
used=root;

[u,g,flag]=lp(root,w,cap,tol,guard,opts,false);

assert(flag>0);

[lo,hi]=bounds(root,w,u);

assert(max([0;g-lo;hi-abs(w)-tol;abs(u)-cap])<=ct);

best=progress(lo,w);

upper=nan;
probe=u;

T=entry(0,1,best,best,true,nan,0);

T(1).lp_calls=1;
T(1).peak_rows=8*numel(u)+6;
T(1).peak_vars=5*numel(u)+3;

if ~any(root.rad) || best>=.95
    return
end

%% Evaluate optimistic online bound

if selective

 n=numel(u);
 r=root.rad;

 active=find(r>0);
 m=numel(active);

 V=2*(dec2bin(0:2^m-1,m)-'0')-1;

 corners=zeros(n,size(V,1));

 corners(active,:)=r(active).*V';

 d=[zeros(n,1),diag(r),-diag(r),corners];

 p=pinv(root.A)*w;

 if norm(u)>1e-8
     p=u;
 end

 for i=1:3

  z=zeros(n,1);

  for k=1:n
      z(k)=sign(root.E(i,:,k)*p);
  end

  d=[d,r.*z,-r.*z]; %#ok<AGROW>

 end

 d=unique(d','rows','stable')';

 Y=zeros(3,n,size(d,2));

 for k=1:size(d,2)

     J=shift(a,b,d(:,k));
     Y(:,:,k)=D*J;

 end

 [upper,probe,ef]=relax(Y,w,cap,tol,opts);

 assert(ef>0 && upper>=best-1e-6,'Online upper LP failed');

 T(1).upper=upper;
 T(1).probes=size(d,2);
 T(1).lp_calls=2;
 T(1).peak_rows=max(T(1).peak_rows,6*size(d,2));

 if upper-best<=gapGoal
     return
 end

end

%% Adaptive partition schedule

targets=[2 4 8 16];

if selective

 targets=[4 8 16];

 if max(root.rad)>=.05
     targets=[8 16];
 end

end

for it=1:numel(targets)

 target=targets(it);
 next=work;

 while numel(next)<target

  N=numel(next);
  idx=1:N;

  if selective

   [gl,gh]=bounds(next,w,probe);

   rank=zeros(1,N);

   for j=1:N

    [ll,hh]=bounds(next(j),w,probe);

    slack=max(0,min([ll-gl;gh-hh]));

    rank(j)=(sum(next(j).B*abs(probe))+ ...
        1e-12*sum(next(j).score))/(1+slack/.003);

   end

   [~,ord]=sort(rank,'descend');

   idx=ord(1:min([4,ceil(N/2),target-N]));

  end

  old=next;
  next(idx)=[];

  for j=reshape(idx,1,[])

   L=old(j);

   sc=L.score;
   sc(L.rad==0)=-inf;

   [~,k]=max(sc);

   assert(L.rad(k)>0);

   r=L.rad;
   r(k)=r(k)/2;

   off=zeros(size(r));
   off(k)=r(k);

   next=[next, ...
       leaf(a,b,D,L.center-off,r), ...
       leaf(a,b,D,L.center+off,r)]; %#ok<AGROW>

  end

 end

 work=next;

 %% Hybrid optimization strategy

 if incremental && numel(work)>=8

  cutTimer=tic;

  [uc,gc,fc,info]=cut_lp( ...
      work,w,cap,tol,guard,opts,probe);

  elapsedCut=1000*toc(cutTimer);

 else

  [uc,gc,fc]=lp(work,w,cap,tol,guard,opts,false);

  info=struct( ...
      'lp_calls',1, ...
      'cut_calls',0, ...
      'fallback',0, ...
      'peak_rows',2*numel(u)+numel(work)*(6*numel(u)+6), ...
      'peak_vars',2*numel(u)+3+3*numel(u)*numel(work), ...
      'cut_rows',0);

  elapsedCut=0;

 end

 cand=nan;
 accepted=false;

 %% Preserve the best certified incumbent

 if fc>0

  [lo,hi]=bounds(work,w,uc);

  cand=progress(lo,w);

  valid=max([0;
      gc-lo;
      hi-abs(w)-tol;
      abs(uc)-cap;
      -gc;
      gc-abs(w)])<=ct;

  if valid && cand>best+1e-8

      u=uc;
      g=gc;
      flag=fc;
      used=work;
      best=cand;
      accepted=true;

  end

  if norm(uc)>1e-8
      probe=uc;
  end

 end

 T(end+1)=entry(it,numel(work),cand,best, ...
     accepted,upper,0); %#ok<AGROW>

 T(end).lp_calls=info.lp_calls;
 T(end).cut_calls=info.cut_calls;
 T(end).fallback=info.fallback;
 T(end).peak_rows=info.peak_rows;
 T(end).peak_vars=info.peak_vars;
 T(end).cut_rows=info.cut_rows;
 T(end).cut_ms=elapsedCut;

 %% Stopping conditions

 if best>=.95 || (selective && upper-best<=gapGoal)
     break
 end

end

end

%% Optimization trace

function e=entry(it,n,cand,best,accepted,upper,probes)

e=struct( ...
    'round',it, ...
    'leaves',n, ...
    'candidate',cand, ...
    'incumbent',best, ...
    'accepted',accepted, ...
    'upper',upper, ...
    'probes',probes, ...
    'lp_calls',0, ...
    'cut_calls',0, ...
    'fallback',0, ...
    'peak_rows',0, ...
    'peak_vars',0, ...
    'cut_rows',0, ...
    'cut_ms',0);

end

%% Independent nonlinear verification

function [rem,claim,extra]=local_check( ...
    M,q,D,L,Y,offsets,w,u,g,tol,ct)

covered=false(1,size(offsets,2));

rem=0;
claim=0;
extra=0;

for j=1:numel(L)

 a=L(j);

 mask=all(abs(offsets-a.center)<=a.rad+1e-12,1);

 covered=covered|mask;

 for k=reshape(find(mask),1,[])

     rem=max(rem,remainder(a,Y(:,:,k),offsets(:,k)));

 end

 for k=0:2

  d=a.center+a.rad.*sin( ...
      (1:numel(q))'*(k+.371*j))*double(k>0);

  J=D*jac(M,q+d);

  rem=max(rem,remainder(a,J,d));

  z=sign(w).*(J*u);

  claim=max([claim;g-z;z-abs(w)-tol]);

  extra=extra+1;

 end

end

assert(all(covered) && max(rem,claim)<=ct, ...
    'Local check failed');

end

%% Fixed experimental scenarios

function [Q,D]=fixed_cases()

% Exact pilot configuration and task manifest.

Q=[
1.388021506649029 -2.367713771743831 3.045604138365874 5.353700352776565 -0.0345607822168752 3.829095840427662 0;
2.547882016778026 -1.81191501091635 2.996065024003003 5.76929824344953 2.777615296566612 0.7915943099276017 0;
-1.298169825336176 -6.195220957739478 -2.886454511995189 3.643700327269396 0.4178120344358129 4.903493730676121 0;
-4.472869705392655 -2.643016653763246 2.443779475385919 2.211088720160021 1.842432066173869 5.511803927416073 0;
0.1183458201727813 -0.002584637170525354 0.01618192113344462 -0.1665566822100944 -0.1602797932159019 -0.1548396537261607 0;
0.1701408341522449 -0.110311513956722 0.0383988957453393 0.0590020181630751 0.06080043716299569 0.03788626304432823 0;
0.6176580841703521 -1.247972485244048 -1.486041995941233 -0.4740734193061553 0.4932242530789335 2.521817435542603 -0.7164501139530213;
-2.169520802661066 -0.5569339585326134 1.018674572110314 -0.2510686690055794 1.988345470197065 2.288744069211277 0.08314463237423553;
1.931576841265398 -0.3084947171802817 0.6901465510040623 -0.6436595366184124 2.8203 2.467550528050494 0.4531386033271931;
-0.008667023648201393 0.2517138086494094 -0.09883563599019578 -1.54595012399487 0.01269499512437402 0.09694194895291948 0.07288811671572065;
-0.1136461155516902 -0.1356257779451688 0.1193157005661817 -1.589554006859275 -0.01899541747662353 0.0595 0.05678762955301641;
-0.04921850922203826 -0.1898611541008865 0.08268916272724207 -1.598722788346625 0.2252439564223336 0.0595 -0.02579956202310966;
0 0 0 0 0 0 0;
0.02016599213655303 0.05451123565289296 0.2690533896442751 -0.01354718110496837 -0.09617205107351716 0.02403418422441215 -0.1975229138233473;
-0.1174759026805176 -0.05605009933332285 0.1078226339466461 0.04091685605035605 0.2463869879833782 0.03672192870619528 -0.01393093531574088;
-0.09953242371246725 -1.459829277169314 1.170481601483787 0.08166562571156533 1.583274180773722 -1.284141348887253 -1.673258720723472;
1.538449154876736 -1.799818179141654 -0.453849577813122 1.025375416928412 -0.06816093538743037 -0.7998997317300509 0.4540240184732161;
0.2396635364741919 1.105805176744784 -0.5393717739076784 1.013638054045285 0.4174872567403463 -1.1212871848066 0.5533578623643994;
];

D=[
0.1631461743207063 0.8015422718799431 0.5752506516241923 0.2171622177714609 0.5395883135543633 -0.8134402393834096 0.962405266494889 -0.2576323703751103 0.08603292833446756;
-0.7667471329628657 0.5738141350399273 -0.2878127386367839 -0.6418792098285395 -0.6919139785104846 0.3305240177834014 -0.009482303681871402 0.4381693562655571 0.8988424228677193;
-0.8162144252327828 0.542700691735716 0.1981665239930647 0.3226555744585596 0.1436539777527316 0.9355516634299974 -0.4792571254689233 -0.8275502968795273 0.2923578523348936;
-0.8251800249088841 -0.3037275848176178 -0.4762640871535774 0.5647201899573968 -0.4241714209684014 -0.707933409783808 0.01300129016118549 -0.8531284544864882 0.5215388831138486;
-0.02763343614636906 0.04613460920347493 -0.9985529485412314 0.2074833861849344 -0.9769146372072199 -0.05087667508317971 0.9778481669788914 0.2085890444005359 -0.0174233433098634;
-0.5988762667329062 0.7329705616639238 0.3226474436255913 -0.7689554376811802 -0.6388510004539358 0.02401945210761065 0.223729193456289 -0.2337168264226548 0.9462144012021383;
-0.1329970731233729 0.3971613641071218 0.9080609172303289 0.4563952902043631 -0.7887390029211025 0.4118180719083359 -0.8797812896509511 -0.4692053240656956 0.07636259718287651;
-0.4322540655489531 -0.274400275411119 -0.8589883070628511 0.7133176277225762 -0.6868062686428076 -0.1395532562614707 -0.551665102028973 -0.6730539638151206 0.4926093553680412;
-0.2423990477615084 0.1948831653805707 -0.9504016274689159 -0.3365606352477448 0.9018911373575105 0.2707753961452399 0.9099283710523312 0.3855034736642798 -0.153027550940428;
-0.01935721801674894 -0.9985422765993504 -0.05038471945380399 0.5220565888224399 -0.05307332369718629 0.8512579752218544 -0.8526911610763477 -0.00982568855196287 0.5223229266141302;
-0.1090041148623378 0.09083215933320406 -0.9898826303021715 -0.4293120741446546 0.8938533467727825 0.1292955430659149 0.8965540953766777 0.4390623114023368 -0.05843835015932986;
-0.8897096749535709 0.3221298120520946 0.3234950980792338 0.1546498986629521 -0.4540395152699491 0.8774574219966278 0.4295347519555892 0.8307108418461334 0.3541460067567312;
-0.8211063140578936 0.5069704705734217 -0.262231506461033 -0.03473984211716597 0.4141891914201451 0.9095276010547457 0.5697170915322221 0.7559287371685832 -0.3224812861838287;
-0.5398175837300254 -0.647660338926577 0.537710946213101 0.7249600279110757 -0.6823383322681785 -0.09406039681318083 0.4278199787609845 0.3390434864423619 0.8378660871964915;
0.232858519174984 0.8675747494758631 -0.4394211694030312 0.906460838258386 -0.3573012352585532 -0.2250879294556148 -0.3522863306339568 -0.345904439628354 -0.8696231712033994;
-0.01751384567347025 0.9780422861316169 0.2076693327098783 -0.2427813360711881 -0.2056449957933769 0.9480334163734054 0.9699229289305489 -0.03381452710865961 0.2410520476809999;
-0.4413999423204598 0.8952839183394919 -0.06027268437841585 0.8388043573147744 0.4355455457332452 0.3266608757437559 0.3187057280144843 0.09363110142797117 -0.9432178305015986;
-0.1672171496012638 -0.5357163314064453 0.8276753210913373 -0.03079264026132071 -0.8362480085236165 -0.5474861473553672 0.9854391093238413 -0.1170353814224807 0.1233388880699392;
0.1709363116587423 0.9539071624732135 -0.2466615145068376 0.2578056383884649 -0.2849266556635313 -0.9232296863227001 -0.9509558508004572 0.09422274818055906 -0.2946269565971206;
-0.4039911354031118 -0.5499986950980668 -0.7309532118447314 0.2302530695988796 -0.83447528474829 0.5006341209751425 -0.8853105028497055 0.033947526193877 0.4637595055730047;
-0.5822699410338636 0.3632595386087991 0.7273267652012697 -0.207521635713255 -0.9313993158616194 0.2990486333749119 0.7860639200976698 0.02319099010886935 0.6177100383662665;
-0.2356226498469127 0.723099053993972 -0.649314811930347 -0.948427497618248 -0.316874242049006 -0.008717596426573286 -0.2120548246107778 0.613773959075237 0.7604697748894439;
-0.6492013566960647 0.3086297502114684 0.6951872235221214 -0.138224035474632 -0.9466306333664358 0.2911778837572809 0.7479516792421131 0.09294149372948317 0.6572139410133019;
-0.4260541527369504 -0.09321025246383037 0.8998831634002432 0.6415953450643606 -0.732403751992542 0.2279038333573853 0.6378348313845394 0.6744602233659711 0.3718469241096133;
1 0 0 0 0 1 0 1 0;
-0.4796941170440849 0.6139416422170737 -0.6268725660172875 -0.50852907401214 -0.7767399537328789 -0.3715820571009867 -0.7150466662796571 0.1405371987299027 0.6848047610928976;
0.9955754856408977 -0.08042738309866811 -0.04858897445708564 0.08085514958768976 0.9967019776239231 0.006900187367987027 -0.04787376291919785 0.01079832618793715 -0.9987950235035693;
-0.9650128080144451 -0.2024730752392511 0.1665981217518269 0.1929241399443763 -0.1180024992330485 0.974092237111803 -0.1775684560804612 0.9721522843556533 0.152935867040032;
0.9960946151460118 0.08534287078762146 0.02262989356682909 -0.08781619119801919 0.9842090011038555 0.1536911146085675 0.009156104007250922 0.1550781627176381 -0.9878597720362591;
-0.3627632498425115 0.8359014452357492 0.4119121246291317 -0.6393346981375466 0.09834038960475704 -0.762614130166598 -0.677977852382415 -0.5399980940940166 0.4987465188387363;
0.2158598274596039 -0.860157784070978 0.4620964416560841 0.2335072916404242 0.5049967223982595 0.8309348079830147 0.9480922316103344 0.07146255571360302 -0.3098616199063966;
-0.4628211033438219 0.4503526443458887 -0.7635306948841499 -0.8011562939262274 0.1561437529949348 0.5777263375535591 0.3794011320515524 0.8790913627896262 0.2885362314626678;
0.4867776568913366 -0.2391766803548067 0.8401440521278689 0.8642600607848636 -0.007846071217260818 -0.5029840817546797 -0.1268938930111482 -0.9709443623302563 -0.2028915601388263;
-0.3761256308360215 -0.866434186403007 -0.3283615544797598 0.9074727401079391 -0.2728896302060891 -0.3194127043293253 0.1871436234264849 -0.418118464502757 0.8889061895682034;
0.1504000584078202 0.1209002758793085 -0.981204843915495 0.03116654407840493 -0.9925807691619671 -0.1175247345031932 0.9881338315031688 0.01290503708419284 0.1530522494337228;
-0.6603515573228693 0.2980179788904802 0.689290290805909 -0.7435359255304304 -0.1307531155262848 -0.6557880375744715 -0.1053097725136068 -0.9455627462195216 0.3079300972216406;
];

end