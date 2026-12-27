# Tab completion for evadersim: subcommands, and run ids for `evadersim play`, newest first.
_evadersim_root=${${(%):-%x}:A:h:h}
export EVADERSIM_COMPLETION=1

_evadersim() {
  if (( CURRENT == 2 )); then
    compadd -- build sim log status validate evaluate extract sweep attach play analysis ardupilot unoQ unoq stop down
  elif [[ $words[2] == play && $words[CURRENT] != -* ]]; then
    zmodload -F zsh/stat b:zstat
    local -a bags ids ended labels
    bags=($_evadersim_root/sim/results/runs/*/*/metadata.yaml(Nom))
    if (( $#bags )); then
      ids=(${bags:h:t})
      zstat -F '%Y-%m-%d %H:%M' -A ended +mtime $bags
      labels=(${ids:^ended})
      labels=("${(@f)$(printf '%s  %s\n' $labels)}")
      compadd -l -V runs -d labels -a ids
    fi
    _files
  else
    _files
  fi
}
compdef _evadersim evadersim
