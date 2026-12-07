function T = run_parameter_sensitivity()
% Run from project root using the updated matched configuration.
setup_paths();
p = config();
assert(isfield(p,'comparison_mode') && string(p.comparison_mode)=="matched", 'Use updated matched config.m');
assert(p.orca.robot_buffer==0 && abs(p.orca.obstacle_margin-p.obstacle_safety_margin)<1e-10, 'Check matched margins');
p.collect_diagnostics = false;
scenarios = ["crossing","exchange","narrow_passage"];
methods = ["ORCA","CBF"];
values = {[.5 1 2 3 5],[.5 1 2 5 10]};
out = fullfile('results','parameter_sensitivity',char(datetime('now','Format','yyyyMMdd_HHmmss')));
mkdir(out); rows = struct([]);
for s=1:numel(scenarios)
    rng(p.seed); scn=get_scenario(scenarios(s),p,4);
    for m=1:2
        for a=values{m}
            q=p; method=methods(m);
            if method=="ORCA", q.orca.time_horizon=a; else, q.cbf.gamma=a; end
            fprintf('\n%s | %s | parameter %.2f\n',char(scenarios(s)),char(method),a);
            r=struct('scenario',scenarios(s),'method',method,'parameter',a,'status',"error",'error_message',"",'completed',false,'completion_pct',NaN,'sim_time_s',NaN,'min_robot_distance_m',NaN,'obstacle_clearance_m',NaN,'safe',false,'path_length_m',NaN,'effort_s',NaN,'variation',NaN,'mean_compute_ms',NaN,'deadline_miss_pct',NaN);
            base=fullfile(out,char(scenarios(s)+"_"+method+"_"+string(a)));
            try
                rng(p.seed);
                h=run_simulation(scn,method,q,[],make_plant("kinematic",q));
                met=compute_metrics(h);
                e=vecnorm(h.X(:,1:2,end)-scn.goals,2,2);
                r.completed=all(e<q.goal_tolerance); r.completion_pct=100*mean(e<q.goal_tolerance);
                r.sim_time_s=h.t(end); r.min_robot_distance_m=met.min_robot_distance;
                r.obstacle_clearance_m=met.min_obstacle_distance-q.robot_radius;
                r.safe=r.min_robot_distance_m>=q.d_safe && r.obstacle_clearance_m>=q.obstacle_safety_margin;
                r.path_length_m=met.total_path_length;
                Z=h.U; Z(:,1,:)=Z(:,1,:)/q.v_max; Z(:,2,:)=Z(:,2,:)/q.omega_max;
                N=size(Z,1); r.effort_s=q.dt*sum(Z.^2,'all')/N;
                r.variation=sum(abs(diff(Z,1,3)),'all')/N;
                r.mean_compute_ms=1000*met.mean_compute_time;
                r.deadline_miss_pct=100*mean(h.compute_time>q.dt);
                r.status="ok"; save([base '.mat'],'h','met','r','q');
            catch ME
                r.status="error"; r.error_message=string(ME.message); warning('%s',ME.message);
            end
            rows=[rows;r]; T=struct2table(rows); writetable(T,fullfile(out,'summary.csv'));
        end
    end
end
save(fullfile(out,'summary.mat'),'T','p');
for s=1:numel(scenarios)
    f=figure('Color','w','Position',[100 100 1100 750]); tiledlayout(2,3);
    fields={'min_robot_distance_m','sim_time_s','effort_s','mean_compute_ms','completion_pct','variation'};
    labels={'Minimum separation (m)','Elapsed simulation time (s)','Normalized effort (s)','Mean controller time (ms)','Final completion (%)','Control variation'};
    for j=1:6
        nexttile; hold on; grid on;
        for m=1:2
            A=T(T.scenario==scenarios(s) & T.method==methods(m),:);
            y=A.(fields{j}); y(A.status~="ok")=NaN;
            plot(A.parameter,y,'-o','DisplayName',char(methods(m)));
            if j==2 || j==3 || j==4 || j==6
                bad=A.status=="ok" & (~A.completed | ~A.safe);
                plot(A.parameter(bad),y(bad),'kx','MarkerSize',10,'HandleVisibility','off');
            end
        end
        if j==1, yline(p.d_safe,'--','Safety threshold','HandleVisibility','off'); end
        xlabel('Parameter value (ORCA: s; CBF: 1/s)'); ylabel(labels{j}); legend('Location','best');
    end
    sgtitle(char(scenarios(s)+" — sensitivity (x: unsafe or incomplete)"),'Interpreter','none');
    exportgraphics(f,fullfile(out,char(scenarios(s)+"_sensitivity.png")),'Resolution',200); savefig(f,fullfile(out,char(scenarios(s)+"_sensitivity.fig"))); close(f);
end
fprintf('\nResults: %s\n',out);
end
