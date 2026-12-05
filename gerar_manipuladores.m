function gerar_manipuladores()
% DUBIK: real benchmark configurations 1 (low sigma) and 50 (mid).
% No experimental rerun. Robotics System Toolbox required.
robots={'universalUR5e','frankaEmikaPanda','kinovaGen3','kukaIiwa14','abbIrb120'};
labels={'UR5e','Franka Panda','Kinova Gen3','KUKA iiwa 14','ABB IRB 120'};
nd=[6 7 7 7 6];
Q=[
    -0.922707358215328 3.78644587691348 -2.88818200772908 3.78110964515679 -3.2264544791983 1.71757252314333 0;
    5.27125947444537 5.6314087300771 -0.08385446542613149 2.90550676138223 -3.45676642356601 -3.37530271549874 0;
    1.84572028852731 0.484904373815342 -0.140854298730637 -0.484112457680483 0.469452719509138 2.5985270452177 -1.97422444183086;
    -0.0462405180457666 -0.123697857527114 0.122493290052978 -1.54440011188383 -0.0671520015343641 0.104735411081727 0.102755435385549;
    0.0800520881309132 0.027275045486825 -0.150748206673268 -0.0082962492923491 -0.470732097554307 0.0622967001746039 0.12521633871649;
    -1.03198574420034 0.275608552457183 0.86366913307968 -1.43131357628778 1.15903687906948 -1.34591053828366 2.77891246250971;
    -0.0677522832621078 -0.321009266429917 0.333786775652301 0.0127196379995851 -0.0541990335236568 0.0046913535144824 -0.103069841312928;
    2.1201537957964 -0.759466788125316 1.95526944401745 -0.387080822799512 -1.18491621768719 -1.56203310150054 -2.18621628305043;
    -2.33732891809277 0.293542201221294 -1.35856705964945 0.680736985646286 -0.0707077633185349 2.08991221490682 0;
    -0.0722497495863577 -1.66492919206861 0.618148790252727 1.99727176224816 -0.481001241389384 3.11488791389786 0;
    ];
out=fullfile(fileparts(mfilename('fullpath')),'DUBIK_robot_figures');
if ~isfolder(out), mkdir(out); end
for mode=1:2
    try
        f=figure('Color','w','Position',[40 40 1600 720]);
        tiledlayout(f,2,5,'TileSpacing','compact','Padding','compact');
        for row=1:2
            for i=1:5
                ax=nexttile; robot=loadrobot(robots{i},'DataFormat','column');
                q=homeConfiguration(robot); q(1:nd(i))=Q(2*i-2+row,1:nd(i))';
                if mode==1
                    show(robot,q,'Parent',ax,'Visuals','on','Frames','off','PreservePlot',false);
                else
                    hold(ax,'on');
                    for j=1:numel(robot.Bodies)
                        body=robot.Bodies{j}; T=getTransform(robot,q,body.Name);
                        if isempty(body.Parent) || strcmp(body.Parent.Name,robot.BaseName)
                            p0=zeros(3,1);
                        else
                            T0=getTransform(robot,q,body.Parent.Name); p0=T0(1:3,4);
                        end
                        p=T(1:3,4);
                        plot3(ax,[p0(1) p(1)],[p0(2) p(2)],[p0(3) p(3)],'-','Color',[.13 .35 .43],'LineWidth',2.5);
                        plot3(ax,p(1),p(2),p(3),'o','MarkerFaceColor',[.1 .52 .58],'MarkerEdgeColor','k','MarkerSize',4);
                    end
                end
                axis(ax,'equal'); grid(ax,'on'); view(ax,135,25);
                xlabel(ax,'x (m)'); ylabel(ax,'y (m)'); zlabel(ax,'z (m)');
                if row==1, tag='low'; else, tag='mid'; end
                title(ax,sprintf('%s | %s',labels{i},tag),'FontSize',10);
            end
        end
        if mode==1, name='manipulators_visual'; else, name='manipulators_skeleton'; end
        drawnow;
        exportgraphics(f,fullfile(out,[name '.png']),'Resolution',300);
        if mode==2, exportgraphics(f,fullfile(out,[name '.pdf']),'ContentType','vector'); end
        savefig(f,fullfile(out,[name '.fig']));
    catch ME
        warning('Figure mode %d failed: %s',mode,ME.message);
    end
end
files=dir(fullfile(out,'*')); files=files(~[files.isdir]);
if ~isempty(files), zip([out '.zip'],{files.name},out); end
fprintf('Figures: %s\n',out);
end
