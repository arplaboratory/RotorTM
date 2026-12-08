function [coefficient,timelist_all] = optimize_traj(finalpath,traj_constant,T_seg_all,cor_constraint,options)
%% Initialization
total_traj_num = traj_constant.total_traj_num;
traj_num = traj_constant.traj_num;
pt_num = traj_constant.pt_num;
dim = traj_constant.dim;
num_coeff = traj_constant.num_coeff;
coeff = [];
timelist = [];
[path_with_time_all, timelist_all] = generate_path_with_time(finalpath,traj_constant,T_seg_all);

%% 

%options = optimoptions('quadprog','Display','iter','MaxIter',200,'TolFun',1e-6,'TolX',1e-6,'TolCon',1e-6);
for i = 1:pt_num-1:total_traj_num+1
    
    %fprintf("The index is %d\n", i);
    if i+pt_num-1 >= total_traj_num+1
        path = finalpath(i:total_traj_num+1,:);
        T_seg = T_seg_all(i:total_traj_num);
    else
        path = finalpath(i:i+traj_num,:);
        T_seg = T_seg_all(i:i+traj_num-1);
    end
    
    if i == total_traj_num+1
        break;
    end
    
    [path_with_time, timelist_i] = generate_path_with_time(path,traj_constant,T_seg,0);
    H = generate_H(traj_constant,timelist_i);
    %H = generate_H_with_toffset(traj_constant,timelist);
    
    %generate constraints
    [A,b,Aeq,beq] = generate_constraint(path_with_time,traj_constant);
    [A_corr,b_corr] = generate_corridor_constraint(cor_constraint,path_with_time,traj_constant);
    A = [A;A_corr];
    b = [b;b_corr];
    
    if isempty(options)
        assert(isempty(A),'RotorTM:TrajectoryOptions','Corridor-constrained Min Derivative requires Optimization Toolbox.');
        % Solve the same equality-constrained objective in the null space.
        columns=1./max(1,max(abs(Aeq),[],1));
        scaled=Aeq.*columns;
        rows=max(1e-12,vecnorm(scaled,2,2));
        scaled=scaled./rows;
        rhs=beq./rows;
        particular=lsqminnorm(scaled,rhs);
        basis=null(scaled);
        cost=(H.*columns).*columns.';
        result=particular-basis*lsqminnorm(basis.'*cost*basis,basis.'*cost*particular);
        result=result+lsqminnorm(scaled,rhs-scaled*result);
        coeff_curr=columns.'.*result;
        exitflag=double(norm(Aeq*coeff_curr-beq,inf)<1e-5);
    else
        [coeff_curr,~,exitflag] = quadprog(H,[],A,b,Aeq,beq,[],[],[],options);
    end
    if exitflag<=0 || isempty(coeff_curr) || any(~isfinite(coeff_curr))
        error('RotorTM:TrajectoryOptimization','Min Derivative solve failed for segment %d (exitflag=%d)',i,exitflag);
    end
    
    coeff = [coeff;coeff_curr];
    %timelist = [timelist;timelist_i];
    
end

coefficient = reshape(coeff,[num_coeff,total_traj_num*dim]);

end
