function rotortm_write_json(path,value)
fid=fopen(path,'w','n','UTF-8');
assert(fid>=0,'RotorTM:OutputFile','Cannot write %s',path);
cleanup=onCleanup(@() fclose(fid));
fprintf(fid,'%s',jsonencode(value,PrettyPrint=true));
end
