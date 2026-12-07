function T = run_scalability_deadlocks(sensitivityDir)
% Run from project root. No controller modifications.
setup_paths(); p=config();
assert(string(p.comparison_mode)=="matched",'Use matched config');
p.collect_diagnostics=false; p.cbf.gamma=2; p.orca.time_horizon=3;
assert(p.cbf.bias_omega>0 && p.orca.right_bias>0,'Enable baseline biases');
out=fullfile('results','scalability_deadlocks',char(datetime('now','Format','yyyyMMdd_HHmmss'))); mkdir(out);
methods=["ORCA","CBF"]; rows=struct([]);
for experiment=["scalability","bias"]
    if experiment=="scalability", scenarios="exchange"; counts=[2 4 8 16 32]; biases=true;
    else, scenarios=["exchange","narrow_passage"]; counts=4; biases=[true false]; end
    for s=scenarios
        for n=counts
            rng(p.seed); scn=get_scenario(s,p,n);
            for m=methods
                for bias=biases
                    q=p; if ~bias, q.cbf.bias_omega=0; q.orca.right_bias=0; end
                    r=struct('experiment',experiment,'scenario',s,'method',m,'N',size(scn.X0,1),'bias_on',bias,'status',"error",'error_message',"",'completion_pct',NaN,'completed',false,'safe',false,'elapsed_s',NaN,'min_distance_m',NaN,'obstacle_clearance_m',NaN,'mean_compute_ms',NaN,'p95_compute_ms',NaN,'max_compute_ms',NaN,'deadline_miss_pct',NaN,'unfinished',NaN,'stalled',NaN,'moving_no_progress',NaN,'progressing_or_other',NaN,'initial_radius_m',max(vecnorm(scn.X0(:,1:2),2,2)),'mean_initial_goal_distance_m',mean(vecnorm(scn.X0(:,1:2)-scn.goals,2,2)));
                    base=fullfile(out,char(experiment+"_"+s+"_"+m+"_N"+string(n)+"_bias"+string(double(bias))));
                    fprintf('\n%s\n',base);
                    try
                        rng(p.seed); h=run_simulation(scn,m,q,[],make_plant("kinematic",q)); met=compute_metrics(h);
                        [d,e]=diagnose(h); r.completion_pct=100*mean(~d.unfinished); r.completed=~any(d.unfinished); r.elapsed_s=h.t(end);
                        r.min_distance_m=met.min_robot_distance; r.obstacle_clearance_m=met.min_obstacle_distance-q.robot_radius;
                        r.safe=r.min_distance_m>=q.d_safe && r.obstacle_clearance_m>=q.obstacle_safety_margin;
                        ct=sort(h.compute_time(isfinite(h.compute_time))); r.mean_compute_ms=1000*mean(ct); r.max_compute_ms=1000*max(ct); r.p95_compute_ms=1000*ct(max(1,ceil(.95*numel(ct)))); r.deadline_miss_pct=100*mean(ct>q.dt);
                        r.unfinished=sum(d.unfinished); r.stalled=sum(d.stalled); r.moving_no_progress=sum(d.moving_no_progress); r.progressing_or_other=r.unfinished-r.stalled-r.moving_no_progress;
                        r.status="ok"; save([base '.mat'],'h','met','r','d','q');
                        if ~r.completed || experiment=="bias", profiles(h,e,base); end
                    catch ME
                        r.status="error"; r.error_message=string(ME.message); warning('%s',ME.message);
                    end
                    rows=[rows;r]; T=struct2table(rows); writetable(T,fullfile(out,'summary.csv'));
                end
            end
        end
    end
end
save(fullfile(out,'summary.mat'),'T','p');
f=figure('Color','w','Position',[100 100 1100 700]); tiledlayout(2,3);
fields={'completion_pct','min_distance_m','mean_compute_ms','p95_compute_ms','deadline_miss_pct','stalled'}; labels={'Final completion (%)','Minimum separation (m)','Mean controller time (ms)','P95 controller time (ms)','Deadline misses (%)','Stalled unfinished robots'};
for j=1:6
    nexttile; hold on; grid on;
    for m=methods
        A=T(T.experiment=="scalability" & T.method==m,:); y=A.(fields{j}); y(A.status~="ok")=NaN; plot(A.N,y,'-o','DisplayName',char(m));
    end
    set(gca,'XScale','log','XTick',[2 4 8 16 32]); xlabel('Number of robots'); ylabel(labels{j}); legend('Location','best');
    if j==2, yline(p.d_safe,'--','HandleVisibility','off'); elseif j==3 || j==4, yline(1000*p.dt,'--','HandleVisibility','off'); end
end
exportgraphics(f,fullfile(out,'scalability.png'),'Resolution',200); savefig(f,fullfile(out,'scalability.fig')); close(f);
B=T(T.experiment=="bias",:); writetable(B,fullfile(out,'bias_summary.csv'));
f=figure('Color','w'); tiledlayout(1,2);
for s=["exchange","narrow_passage"]
    nexttile; Y=nan(2,2); for i=1:2, for j=1:2, A=B(B.scenario==s & B.method==methods(i) & B.bias_on==(j==1),:); if ~isempty(A), Y(i,j)=A.completion_pct; end; end; end
    bar(Y); set(gca,'XTickLabel',cellstr(methods)); ylim([0 105]); ylabel('Final completion (%)'); title(s,'Interpreter','none'); legend('Bias ON','Bias OFF'); grid on;
end
exportgraphics(f,fullfile(out,'bias_comparison.png'),'Resolution',200); savefig(f,fullfile(out,'bias_comparison.fig')); close(f);
% Reuse sensitivity histories, if available.
if nargin<1
    dirs=dir(fullfile('results','parameter_sensitivity','*')); dirs=dirs([dirs.isdir]); dirs=dirs(~ismember({dirs.name},{'.','..'}));
    sensitivityDir=""; if ~isempty(dirs), [~,ix]=sort({dirs.name}); sensitivityDir=fullfile(dirs(ix(end)).folder,dirs(ix(end)).name); end
end
S=struct([]);
if strlength(string(sensitivityDir))>0
    files=dir(fullfile(sensitivityDir,'*.mat'));
    for k=1:numel(files)
        if strcmp(files(k).name,'summary.mat'), continue; end
        a=load(fullfile(files(k).folder,files(k).name),'h','r'); if ~isfield(a,'h') || ~isfield(a,'r'), continue; end
        [d,e]=diagnose(a.h); if ~any(d.unfinished), continue; end
        z=struct('file',string(files(k).name),'scenario',a.r.scenario,'method',a.r.method,'parameter',a.r.parameter,'unfinished',sum(d.unfinished),'stalled',sum(d.stalled),'moving_no_progress',sum(d.moving_no_progress),'progressing_or_other',sum(d.unfinished & ~d.stalled & ~d.moving_no_progress)); S=[S;z];
        profiles(a.h,e,fullfile(out,['sensitivity_' erase(files(k).name,'.mat')]));
    end
end
if ~isempty(S), writetable(struct2table(S),fullfile(out,'sensitivity_deadlock_summary.csv')); end
fprintf('\nResults: %s\n',out);
end

function [d,e]=diagnose(h)
p=h.params; N=size(h.X,1); K=size(h.X,3); e=zeros(N,K);
for k=1:K, e(:,k)=vecnorm(h.X(:,1:2,k)-h.scenario.goals,2,2); end
j=find(h.t>=h.t(end)-5,1); d.unfinished=e(:,end)>=p.goal_tolerance;
exc=zeros(N,1); for k=j:K, exc=max(exc,vecnorm(h.X(:,1:2,k)-h.X(:,1:2,j),2,2)); end
progress=e(:,j)-e(:,end); d.stalled=d.unfinished & exc<.05; d.moving_no_progress=d.unfinished & exc>=.05 & progress<.05;
d.excursion_m=exc; d.goal_progress_m=progress;
end

function profiles(h,e,base)
f=figure('Visible','off','Color','w','Position',[100 100 900 650]); tiledlayout(2,2);
nexttile; plot(h.t,e'); xlabel('Time (s)'); ylabel('Distance to goal (m)'); grid on;
nexttile; plot(h.t(1:end-1),reshape(h.U(:,1,:),size(h.U,1),[])'); xlabel('Time (s)'); ylabel('Linear command (m/s)'); grid on;
nexttile; plot(h.t(1:end-1),reshape(h.U(:,2,:),size(h.U,1),[])'); xlabel('Time (s)'); ylabel('Angular command (rad/s)'); grid on;
nexttile; hold on; for i=1:size(h.X,1), plot(squeeze(h.X(i,1,:)),squeeze(h.X(i,2,:))); end; plot(h.scenario.goals(:,1),h.scenario.goals(:,2),'kx'); axis equal; grid on; xlabel('x (m)'); ylabel('y (m)');
exportgraphics(f,[base '_profiles.png'],'Resolution',180); close(f);
end
