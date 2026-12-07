function T = run_physics_validation()
% Run from project root with CoppeliaSim open and stopped.
setup_paths(); p=config();
assert(isfield(p,'comparison_mode') && string(p.comparison_mode)=="matched",'Use matched config');
assert(p.orca.robot_buffer==0 && abs(p.orca.obstacle_margin-p.obstacle_safety_margin)<1e-10,'Check matched margins');
p.collect_diagnostics=false; p.coppelia.realtime=false;
p.cbf.gamma=2; p.orca.time_horizon=3; p.cbf.bias_omega=2; p.orca.right_bias=.15;
out=fullfile('results','physics_validation',char(datetime('now','Format','yyyyMMdd_HHmmss'))); mkdir(out);
rows=struct([]); scenarios=["crossing","exchange","narrow_passage"]; methods=["Nominal","ORCA","CBF"];
for dt=[.05 .025]
 for s=scenarios
  for method=methods
   if dt==.025 && (s~="narrow_passage" || method=="Nominal"), continue; end
   q=p; q.dt=dt; q.max_steps=ceil(q.T_max/dt); rng(q.seed); scn=get_scenario(s,q,4);
   % Matched kinematic reference at each time step, followed by physics.
   for plantKind=["kinematic","coppelia"]
    fprintf('\n%s | %s | %s | dt %.3f\n',s,method,plantKind,dt);
    r=struct('scenario',s,'method',method,'plant',plantKind,'dt',dt,'status',"error",'error_message',"",'completion_pct',NaN,'completed',false,'sim_time_s',NaN,'min_robot_distance_m',NaN,'obstacle_clearance_m',NaN,'safe',false,'robot_collision_proxy',false,'obstacle_collision_proxy',false,'path_length_m',NaN,'mean_compute_ms',NaN,'deadline_miss_pct',NaN,'v_rmse_m_s',NaN,'omega_rmse_rad_s',NaN,'lateral_rms_m_s',NaN,'max_commanded_wheel_rad_s',NaN,'effort_s',NaN);
    base=fullfile(out,sprintf('%s_%s_%s_dt%03d',s,method,plantKind,round(dt*1000)));
    try
     rng(q.seed); h=run_simulation(scn,method,q,[],make_plant(plantKind,q)); met=compute_metrics(h);
     e=vecnorm(h.X(:,1:2,end)-scn.goals,2,2); r.completed=all(e<q.goal_tolerance); r.completion_pct=100*mean(e<q.goal_tolerance);
     r.sim_time_s=h.t(end); r.min_robot_distance_m=met.min_robot_distance; r.obstacle_clearance_m=met.min_obstacle_distance-q.robot_radius;
     r.safe=r.min_robot_distance_m>=q.d_safe && r.obstacle_clearance_m>=q.obstacle_safety_margin;
     r.robot_collision_proxy=r.min_robot_distance_m<2*q.robot_radius; r.obstacle_collision_proxy=r.obstacle_clearance_m<0;
     r.path_length_m=met.total_path_length; r.mean_compute_ms=1000*met.mean_compute_time; r.deadline_miss_pct=100*mean(h.compute_time>dt);
     dx=diff(h.X(:,1,:),1,3)/dt; dy=diff(h.X(:,2,:),1,3)/dt;
     da=diff(h.X(:,3,:),1,3); da=atan2(sin(da),cos(da)); th=h.X(:,3,1:end-1)+da/2;
     ve=dx.*cos(th)+dy.*sin(th); lateral=-dx.*sin(th)+dy.*cos(th); we=da/dt;
     r.v_rmse_m_s=sqrt(mean((ve-h.U(:,1,:)).^2,'all')); r.omega_rmse_rad_s=sqrt(mean((we-h.U(:,2,:)).^2,'all')); r.lateral_rms_m_s=sqrt(mean(lateral.^2,'all'));
     W1=(h.U(:,1,:)+q.wheel_base*h.U(:,2,:)/2)/q.wheel_radius; W2=(h.U(:,1,:)-q.wheel_base*h.U(:,2,:)/2)/q.wheel_radius;
     r.max_commanded_wheel_rad_s=max([abs(W1(:));abs(W2(:))]); r.effort_s=dt*sum((h.U(:,1,:)/q.v_max).^2+(h.U(:,2,:)/q.omega_max).^2,'all')/size(h.U,1);
     r.status="ok"; save([base '.mat'],'h','met','r','q','ve','we','lateral');
    catch ME
     r.status="error"; r.error_message=string(ME.message); warning('%s',ME.message);
    end
    rows=[rows;r]; T=struct2table(rows); writetable(T,fullfile(out,'summary.csv'));
   end
  end
 end
end
save(fullfile(out,'summary.mat'),'T','p');
for s=scenarios
 f=figure('Color','w','Position',[100 100 1100 750]); tiledlayout(2,3);
 fields={'min_robot_distance_m','completion_pct','sim_time_s','v_rmse_m_s','omega_rmse_rad_s','max_commanded_wheel_rad_s'};
 labels={'Minimum separation (m)','Final completion (%)','Elapsed time (s)','Linear tracking RMSE (m/s)','Angular tracking RMSE (rad/s)','Peak commanded wheel speed (rad/s)'};
 for j=1:6
  nexttile; hold on; grid on; Y=nan(3,2);
  for m=1:3
   for b=1:2
    kinds=["kinematic","coppelia"]; A=T(T.scenario==s & T.method==methods(m) & T.plant==kinds(b) & T.dt==.05 & T.status=="ok",:);
    if ~isempty(A), z=A.(fields{j}); Y(m,b)=z(1); end
   end
  end
  bar(Y); xticks(1:3); xticklabels(methods); ylabel(labels{j}); legend('Kinematic','CoppeliaSim','Location','best');
  if j==1, yline(p.d_safe,'--','Safety threshold','HandleVisibility','off'); end
 end
 sgtitle(char(s),'Interpreter','none'); exportgraphics(f,fullfile(out,char(s+"_physics.png")),'Resolution',200); savefig(f,fullfile(out,char(s+"_physics.fig"))); close(f);
end
A=T(T.scenario=="narrow_passage" & T.method~="Nominal",:); writetable(A,fullfile(out,'discretization.csv'));
fprintf('\nResults: %s\n',out);
end