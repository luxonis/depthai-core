#pragma once

#include <cstdint>
#include <numeric>
#include <tuple>
#include <utility>
#include <vector>

namespace dai {
namespace utility {

/*
 * C++ port of NumPy's generic (portable scalar) argsort (introsort), taken from
 * numpy/_core/src/npysort/{quicksort.hpp, npysort_heapsort.h} and numpy/_core/src/common/numpy_tag.h
 * at tag v2.5.1. Parsers ported from Python use it to order equal scores as np.argsort does.
 *
 * NumPy is licensed under the BSD 3-Clause License:
 *   Copyright (c) 2005-2025, NumPy Developers. All rights reserved.
 * The sorting code is due to Charles R. Harris for numarray. See
 * https://github.com/numpy/numpy/blob/v2.5.1/LICENSE.txt for the full license text; redistribution
 * of this derived code retains the above copyright notice per the license.
 *
 * Note: recent numpy builds dispatch argsort of 32-bit dtypes to CPU-specific x86-simd-sort kernels
 * on AVX2/AVX-512 hardware, whose ordering of equal values differs per CPU. The generic scalar
 * algorithm ported here is numpy's portable semantics used on all other hardware.
 */

inline bool floatLess(float a, float b) {
    return a < b || (b != b && a == a);
}

inline int npyGetMsb(std::int64_t num) {
    int msb = 0;
    while(num >>= 1) {
        msb++;
    }
    return msb;
}

constexpr std::int64_t SMALL_QUICKSORT = 15;

inline void argHeapSort(const float* v, std::int64_t* tosort, std::int64_t n) {
    std::int64_t* a = tosort - 1;

    for(std::int64_t l = n >> 1; l > 0; --l) {
        const std::int64_t tmp = a[l];
        std::int64_t i = l;
        std::int64_t j = l << 1;
        while(j <= n) {
            if(j < n && floatLess(v[a[j]], v[a[j + 1]])) {
                j += 1;
            }
            if(floatLess(v[tmp], v[a[j]])) {
                a[i] = a[j];
                i = j;
                j += j;
            } else {
                break;
            }
        }
        a[i] = tmp;
    }

    for(; n > 1;) {
        const std::int64_t tmp = a[n];
        a[n] = a[1];
        n -= 1;
        std::int64_t i = 1;
        std::int64_t j = 2;
        while(j <= n) {
            if(j < n && floatLess(v[a[j]], v[a[j + 1]])) {
                j++;
            }
            if(floatLess(v[tmp], v[a[j]])) {
                a[i] = a[j];
                i = j;
                j += j;
            } else {
                break;
            }
        }
        a[i] = tmp;
    }
}

inline void argQuickSort(const float* v, std::int64_t* tosort, std::int64_t num) {
    if(num < 1) {
        return;
    }
    std::int64_t* pl = tosort;
    std::int64_t* pr = tosort + num - 1;
    std::vector<std::pair<std::int64_t*, std::int64_t*>> stack;
    std::vector<int> depth;
    int cdepth = npyGetMsb(num) * 2;

    for(;;) {
        if(cdepth < 0) {
            argHeapSort(v, pl, pr - pl + 1);
            if(stack.empty()) {
                break;
            }
            std::tie(pl, pr) = stack.back();
            stack.pop_back();
            cdepth = depth.back();
            depth.pop_back();
            continue;
        }
        while((pr - pl) > SMALL_QUICKSORT) {
            std::int64_t* pm = pl + ((pr - pl) >> 1);
            if(floatLess(v[*pm], v[*pl])) {
                std::swap(*pm, *pl);
            }
            if(floatLess(v[*pr], v[*pm])) {
                std::swap(*pr, *pm);
            }
            if(floatLess(v[*pm], v[*pl])) {
                std::swap(*pm, *pl);
            }
            const float vp = v[*pm];
            std::int64_t* pi = pl;
            std::int64_t* pj = pr - 1;
            std::swap(*pm, *pj);
            for(;;) {
                do {
                    ++pi;
                } while(floatLess(v[*pi], vp));
                do {
                    --pj;
                } while(floatLess(vp, v[*pj]));
                if(pi >= pj) {
                    break;
                }
                std::swap(*pi, *pj);
            }
            std::int64_t* pk = pr - 1;
            std::swap(*pi, *pk);
            if(pi - pl < pr - pi) {
                stack.emplace_back(pi + 1, pr);
                pr = pi - 1;
            } else {
                stack.emplace_back(pl, pi - 1);
                pl = pi + 1;
            }
            depth.push_back(--cdepth);
        }

        for(std::int64_t* pi = pl + 1; pi <= pr; ++pi) {
            const std::int64_t vi = *pi;
            const float vp = v[vi];
            std::int64_t* pj = pi;
            std::int64_t* pk = pi - 1;
            while(pj > pl && floatLess(vp, v[*pk])) {
                *pj-- = *pk--;
            }
            *pj = vi;
        }
        if(stack.empty()) {
            break;
        }
        std::tie(pl, pr) = stack.back();
        stack.pop_back();
        cdepth = depth.back();
        depth.pop_back();
    }
}

inline std::vector<std::int64_t> argsortAscending(const std::vector<float>& values) {
    const std::int64_t num = static_cast<std::int64_t>(values.size());

    std::vector<std::int64_t> order(num);
    std::iota(order.begin(), order.end(), 0);
    argQuickSort(values.data(), order.data(), num);
    return order;
}

}  // namespace utility
}  // namespace dai
