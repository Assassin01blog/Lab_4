// ============================================================
// Max-куча размера k (собственная реализация, Р3)
// ============================================================
// Инвариант: top() — САМЫЙ «ПЛОХОЙ» по less_ элемент
// (max в порядке less_). Для kNN: top() = худший из накопленных,
// его можно заменить на лучшего кандидата.
//
// Для каждого ребра parent → child:
//   less_(parent, child) == false   (parent НЕ лучше child)
// ============================================================
#pragma once

#include <vector>
#include <algorithm>
#include <cstddef>

using namespace std;

template <class T, class Less>
class MaxHeap {
    vector<T> d_;
    Less less_;     // «a лучше b» → less_(a, b) == true
public:
    explicit MaxHeap(Less l = Less{}) : less_(l) {}

    void push(const T& c) { d_.push_back(c); sift_up((int)d_.size() - 1); }
    void pop() { d_[0] = d_.back(); d_.pop_back(); if (!d_.empty()) sift_down(0); }
    const T& top() const { return d_[0]; }
    size_t size() const { return d_.size(); }
    bool empty() const { return d_.empty(); }

    // Извлечь все элементы в порядке best-to-worst (best первым).
    // Для kNN: возвращает k ближайших по возрастанию расстояния.
    vector<T> extract_sorted() {
        vector<T> out;
        while (!d_.empty()) { out.push_back(d_[0]); pop(); }
        reverse(out.begin(), out.end());   // теперь best-to-worst
        return out;
    }
private:
    void sift_up(int i) {
        while (i > 0) {
            int p = (i - 1) / 2;
            // parent ЛУЧШЕ child → инвариант нарушен, child (худший) всплывает
            if (less_(d_[p], d_[i])) { swap(d_[p], d_[i]); i = p; }
            else break;
        }
    }
    void sift_down(int i) {
        int n = (int)d_.size();
        while (true) {
            int l = 2 * i + 1, r = 2 * i + 2, worst = i;
            // Ищем самого «плохого» из i, l, r
            if (l < n && less_(d_[worst], d_[l])) worst = l;
            if (r < n && less_(d_[worst], d_[r])) worst = r;
            if (worst != i) { swap(d_[i], d_[worst]); i = worst; }
            else break;
        }
    }
};