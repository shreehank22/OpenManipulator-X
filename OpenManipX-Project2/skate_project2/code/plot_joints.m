function fig = plot_joints(t,data,ref,lim,ylab,ttl,leg,tiles)
    % 2x2 grid, one tile per joint (or per coordinate)
    % data : 4xN main curve (solid)
    % ref  : 4xN, or a cell array of 4xN curves, drawn dashed/dotted ([] for none)
    % lim  : +-lim dotted horizontal lines ([] for none)
    % ylab : y-label string, or cell array of 4 labels (one per tile)
    % leg  : cell array of legend labels, main curve first (default {'$q$','$q_d$'})
    % tiles: cell array of 4 tile titles (default "Joint i")
    if nargin < 7 || isempty(leg)
        leg = {'$q$','$q_d$'};
    end
    if nargin < 8 || isempty(tiles)
        tiles = {"Joint 1","Joint 2","Joint 3","Joint 4"};
    end
    if ~iscell(ylab)
        ylab = {ylab,ylab,ylab,ylab};
    end
    if ~isempty(ref) && ~iscell(ref)
        ref = {ref};
    end
    styles = {'--',':','-.'};

    fig = figure('Name',ttl,'Units','inches','Position',[1 1 7 4.5]);
    theme(fig,'light');
    tl = tiledlayout(fig,2,2);
    for i = 1:4
        nexttile(tl);
        plot(t,data(i,:),'LineWidth',1.2); hold on;
        for r = 1:numel(ref)
            plot(t,ref{r}(i,:),styles{r},'LineWidth',1.2);
        end
        if ~isempty(lim)
            yline(lim,':'); yline(-lim,':');
        end
        grid on;
        set(gca,'TickLabelInterpreter','latex');
        xlabel('$t$ [s]','Interpreter','latex');
        ylabel(ylab{i},'Interpreter','latex');
        title(tiles{i},'Interpreter','latex');
        if i == 1 && ~isempty(ref)
            legend(leg{1:numel(ref)+1},'Location','best','Interpreter','latex');
        end
    end
    title(tl,ttl,'Interpreter','latex');
end
