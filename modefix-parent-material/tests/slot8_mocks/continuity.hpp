#pragma once
namespace robot::continuity {
enum class Code{task_competition};enum class Effect{global};
struct Ledger{template<class... A>void note(A...){}};inline Ledger ledger;
}
