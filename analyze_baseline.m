function T = analyze_baseline(folder)
% Offline analysis of saved matched baseline histories. No simulations.
if nargin==0
    d=dir(fullfile('results','matched_baseline','*'));
    d=d([d.isdir] & ~ismember({d.name},{'.','..'}));
    assert(~isempty(d),'No baseline folders found.');
    [~,j]=max([d.datenum]); folder=fullfile(d(j).folder,d(j).name);
end
out=fullfile(folder,'extended_analysis'); if ~exist(out,'dir'), mkdir(out); end
scenarios=["crossing","exchange","narrow_passage"];
methods=["Nominal","ORCA","CBF"]; rows=struct([]);
for s=scenarios
    f=figure('Color','w','Position',[100 100 1200 900]);
    tl=tiledlayout(f,3,3,'TileSpacing','compact'); title(tl,strrep(s,'_',' '));
    ax=gobjects(9,1); for j=1:9, ax(j)=nexttile(tl); hold(ax(j),'on'); grid(ax(j),'on'); end
    names={'Minimum robot distance (m)','Obstacle surface clearance (m)','Mean linear speed (m/s)','Mean absolute angular speed (rad/s)','Mean distance to goal (m)','Maximum wheel speed (rad/s)','ORCA violations per step','CBF active constraints per step','Cumulative normalized effort (s)'};
    for j=1:9, title(ax(j),names{j}); xlabel(ax(j),'Time (s)'); end
    for m=methods
        a=load(fullfile(folder,char(s+"_"+m+".mat")),'history'); h=a.history; p=h.params;
        X=h.X; U=h.U; t=h.t(:); tc=t(1:end-1); dt=diff(t); N=size(X,1); K=size(U,3);
        assert(numel(dt)==K,'History time dimension mismatch.');
        v=reshape(U(:,1,:),N,K); w=reshape(U(:,2,:),N,K);
        e=zeros(N,K+1); sep=inf(K+1,1); obs=sep;
        O=h.scenario.obstacles;
        for k=1:K+1
            P=X(:,1:2,k); e(:,k)=vecnorm(P-h.scenario.goals,2,2);
            for i=1:N
                for j=i+1:N, sep(k)=min(sep(k),norm(P(i,:)-P(j,:))); end
                for j=1:size(O,1), obs(k)=min(obs(k),norm(P(i,:)-O(j,1:2))-O(j,3)-p.robot_radius); end
            end
        end
        W=h.diagnostics.wheel_speeds; wheel=reshape(max(max(abs(W),[],1),[],2),K,1);
        z=(v/p.v_max).^2+(w/p.omega_max).^2; effort=mean(z,1)'.*dt;
        variation=sum(abs(diff(v/p.v_max,1,2))+abs(diff(w/p.omega_max,1,2)),'all')/N;
        r=struct('scenario',s,'method',m,'N',N,'duration_s',t(end)-t(1),'min_robot_distance_m',min(sep),'min_obstacle_clearance_m',min(obs),'mean_speed_m_s',sum(mean(abs(v),1)'.*dt)/sum(dt),'mean_abs_omega_rad_s',sum(mean(abs(w),1)'.*dt)/sum(dt),'normalized_effort_s',sum(effort),'normalized_total_variation',variation,'max_wheel_rad_s',max(wheel),'robot_margin_violation_sample_pct',100*mean(sep<p.d_safe),'robot_overlap_sample_pct',100*mean(sep<2*p.robot_radius),'obstacle_margin_violation_sample_pct',NaN,'mean_goal_error_final_m',mean(e(:,end)),'low_speed_robot_time_pct',100*sum(mean(abs(v)<0.05,1)'.*dt)/sum(dt));
        if ~isempty(O), r.obstacle_margin_violation_sample_pct=100*mean(obs<p.obstacle_safety_margin); end
        rows=[rows;r];
        plot(ax(1),t,sep,'DisplayName',m); if ~isempty(O), plot(ax(2),t,obs,'DisplayName',m); end
        plot(ax(3),tc,mean(abs(v),1),'DisplayName',m); plot(ax(4),tc,mean(abs(w),1),'DisplayName',m);
        plot(ax(5),t,mean(e,1),'DisplayName',m); plot(ax(6),tc,wheel,'DisplayName',m);
        plot(ax(9),t,[0;cumsum(effort)],'DisplayName',m);
        D=h.diagnostics;
        if m=="ORCA"
            stairs(ax(7),tc,sum(D.desired_violations,1),'DisplayName','Before mapping');
            stairs(ax(7),tc,sum(D.executable_violations,1),'DisplayName','After mapping');
            stairs(ax(7),tc,sum(D.mapping_induced_violations,1),'DisplayName','Mapping-induced');
        elseif m=="CBF"
            stairs(ax(8),tc,sum(D.active_constraints,1),'DisplayName','Active');
            stairs(ax(8),tc,sum(D.constraint_violations,1),'DisplayName','Violated');
        end
    end
    yline(ax(1),p.d_safe,'--','Safety threshold','HandleVisibility','off');
    yline(ax(1),2*p.robot_radius,':','Contact threshold','HandleVisibility','off');
    if ~isempty(O), yline(ax(2),p.obstacle_safety_margin,'--','Safety threshold','HandleVisibility','off'); else, text(ax(2),.5,.5,'No static obstacles','Units','normalized','HorizontalAlignment','center'); end
    for j=[1 3 4 5 6 7 8 9], legend(ax(j),'show','Location','best'); end
    if ~isempty(O), legend(ax(2),'show','Location','best'); end
    exportgraphics(f,fullfile(out,char(s+"_profiles.png")),'Resolution',200); savefig(f,fullfile(out,char(s+"_profiles.fig"))); close(f);
end
T=struct2table(rows); writetable(T,fullfile(out,'extended_summary.csv')); save(fullfile(out,'extended_summary.mat'),'T'); disp(T); fprintf('Saved to %s\n',out);
end
