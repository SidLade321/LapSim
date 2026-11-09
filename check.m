function ok = check(name, cond)
% CHECK  Print PASS/FAIL for one test condition and return it.
ok = logical(cond);
if ok, fprintf('PASS  %s\n', name);
else,  fprintf('FAIL  %s\n', name);
end
end
