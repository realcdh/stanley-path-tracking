% Stanley 개선 : 절제 실험, 스윕, 공식 평가
cd(fileparts(mfilename('fullpath'))); addpath(fullfile(pwd,'evaluation'));
mdl='PathTracking_26_02_261125'; load_system(mdl); set_param(mdl,'Dirty','off');
ch=find(sfroot,'-isa','Stateflow.EMChart','Path',[mdl '/Path Tracking Controller/Stanley']); assert(numel(ch)==1);
B=ch.Script; F=fileread('Stanley_22011895.m');
p=@(s,n,v) regexprep(s,['(\n\s+' n '\s*=\s*)[\d.]+;'],['$1' num2str(v) ';'],'once');
V={ 'Baseline',B; 'Baseline k=1.5',p(B,'k',1.5); 'Baseline k=2.0',p(B,'k',2.0); 'Baseline k=2.5',p(B,'k',2.5); 'Baseline k=3.0',p(B,'k',3.0); ...
    '+보상',p(p(F,'T_d',0),'k_r',0); '최종 - 요감쇠',p(F,'k_r',0); '최종',F; '최종 - 보상',p(F,'C_ss',0); '최종 - preview',p(F,'T_d',0); ...
    'k=1.0',p(F,'k',1); 'k=1.5',p(F,'k',1.5); 'k=2.0',p(F,'k',2); 'k=3.0',p(F,'k',3); 'k=3.5',p(F,'k',3.5);...
    'T_d=0.05',p(F,'T_d',0.05);'T_d=0.09',p(F,'T_d',0.09);'T_d=0.13',p(F,'T_d',0.13);'T_d=0.15',p(F,'T_d',0.15);'T_d=0.20',p(F,'T_d',0.20);'T_d=0.30',p(F,'T_d',0.30); 'k_r=0.05',p(F,'k_r',0.05);'k_r=0.15',p(F,'k_r',0.15)};
ES=cell(size(V,1),1); fid=fopen('ev_stanley.txt','w');
for i=1:size(V,1)
  ch.Script=V{i,2};
  E=pt_evaluate(mdl,2,'KeepLog',ismember(V{i,1},{'Baseline','최종','+보상','최종 - 요감쇠'}),'Verbose',false); ES{i}=E;
  a=arrayfun(@(s)s.M.Max_acc_g,E.scen);
  over04=arrayfun(@(s)s.M.Max_acc_g>0.4,E.scen);
  fprintf(fid,'%s | J=%.4f eta=%.1f feas=%d | amax %.4f %.4f %.4f | 0.4g_fail=%d |',V{i,1},E.J,E.eta_raw,E.feasible,a,any(over04));
  for q=1:2, M=E.scen(q).M; fprintf(fid,' [%s rmse %.4f max %.4f jerk %.4f swa %.4f bias %.4f cv %.4f st %.4f J %.4f]',E.scen(q).name,M.RMSE_ey,M.Max_ey,M.RMS_jerk,M.RMS_SWA_rate,M.Mean_ey,M.RMSE_ey_curve,M.RMSE_ey_straight,E.scen(q).R.J); end
  fprintf(fid,' ey0: max %.3f rmse %.4f\n',E.scen(3).M.Max_ey,E.scen(3).M.RMSE_ey);
end
fclose(fid); names=V(:,1); save('ev_stanley.mat','ES','names');
ch.Script=F; E=pt_evaluate(mdl,2,'Verbose',false); pt_print_eval(E);
bdclose('all');
