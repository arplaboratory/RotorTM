function y=pf_python_round(x)
% Python round uses nearest even at ties; MATLAB round uses ties away from zero.
lo=floor(x);fraction=x-lo;y=floor(x+0.5);
ties=(fraction==0.5);y(ties)=lo(ties)+mod(lo(ties),2);
end
