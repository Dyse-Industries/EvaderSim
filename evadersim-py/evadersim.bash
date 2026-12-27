# Tab completion for evadersim: subcommands, and run ids for `evadersim play`.
_evadersim_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
export EVADERSIM_COMPLETION=1

_evadersim() {
  local cur=${COMP_WORDS[COMP_CWORD]} words=""
  if [[ $COMP_CWORD == 1 ]]; then
    words="build sim log status validate evaluate extract sweep attach play analysis ardupilot unoQ unoq stop down"
  elif [[ ${COMP_WORDS[1]} == play ]]; then
    words=$(cd "$_evadersim_root/sim/results/runs" 2>/dev/null && ls -d */*/metadata.yaml 2>/dev/null | cut -d/ -f1)
  fi
  COMPREPLY=($(compgen -W "$words" -- "$cur"))
}
# -o default completes file names when nothing above matches.
complete -o default -F _evadersim evadersim
