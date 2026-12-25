// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      sample_matrix.hpp
 * @brief     The samples of a trajectory: rows of doubles in blocks
 * @date      2026-12-23
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * One row per output time, one column per signal.  The rows lie one after
 * the other in blocks of `block_rows` rows: appending a sample copies its
 * row and nothing else (no allocation per sample, no growth of one large
 * array that would hold every sample twice), and a reader walking the
 * samples walks memory in order.  A row is a `SampleRow`,
 * a `std::span`.
 */

#pragma once

#include <algorithm>
#include <compare>
#include <cstddef>
#include <initializer_list>
#include <iterator>
#include <span>
#include <stdexcept>
#include <vector>

namespace gtopt::stab
{

/// The values of one sample: a view that compares by value.
class SampleRow : public std::span<const double>
{
public:
  using std::span<const double>::span;
  // NOLINTNEXTLINE(google-explicit-constructor)
  SampleRow(std::span<const double> row) noexcept
      : std::span<const double>(row)
  {
  }
  friend bool operator==(const SampleRow& a, const SampleRow& b) noexcept
  {
    return std::ranges::equal(a, b);
  }
};

class SampleMatrix
{
public:
  using value_type = SampleRow;

  /// Rows per block.
  static constexpr std::size_t block_rows = 256;

  SampleMatrix() = default;
  SampleMatrix(std::initializer_list<std::vector<double>> rows)
  {
    for (const auto& r : rows) {
      push_back(r);
    }
  }
  /// The rows of @p rows (also what the JSON contract builds from).
  // NOLINTNEXTLINE(google-explicit-constructor)
  SampleMatrix(const std::vector<std::vector<double>>& rows)
  {
    for (const auto& r : rows) {
      push_back(r);
    }
  }

  /// Append one row; every row has the size of the first one (throws
  /// std::invalid_argument otherwise).
  void push_back(std::span<const double> row)
  {
    if (m_rows_ == 0) {
      m_columns_ = row.size();
    } else if (row.size() != m_columns_) {
      throw std::invalid_argument("SampleMatrix: a row of another size");
    }
    if (m_rows_ % block_rows == 0) {
      m_blocks_.emplace_back().reserve(block_rows * m_columns_);
    }
    m_blocks_.back().append_range(row);
    ++m_rows_;
  }

  [[nodiscard]] std::size_t size() const noexcept { return m_rows_; }
  [[nodiscard]] bool empty() const noexcept { return m_rows_ == 0; }
  [[nodiscard]] std::size_t columns() const noexcept { return m_columns_; }

  [[nodiscard]] SampleRow operator[](std::size_t row) const
  {
    return std::span {m_blocks_[row / block_rows]}.subspan(
        (row % block_rows) * m_columns_, m_columns_);
  }
  [[nodiscard]] SampleRow front() const { return (*this)[0]; }
  [[nodiscard]] SampleRow back() const { return (*this)[m_rows_ - 1]; }

  /// Random access over the rows; dereferences to a span by value.
  class const_iterator
  {
  public:
    using value_type = SampleRow;
    using difference_type = std::ptrdiff_t;
    using iterator_concept = std::random_access_iterator_tag;
    using iterator_category = std::input_iterator_tag;
    using reference = value_type;
    using pointer = void;

    const_iterator() = default;
    const_iterator(const SampleMatrix& m, std::size_t row) noexcept
        : m_matrix_(&m)
        , m_row_(static_cast<difference_type>(row))
    {
    }

    value_type operator*() const { return (*this)[0]; }
    value_type operator[](difference_type k) const
    {
      return (*m_matrix_)[static_cast<std::size_t>(m_row_ + k)];
    }
    const_iterator& operator+=(difference_type k) noexcept
    {
      m_row_ += k;
      return *this;
    }
    const_iterator& operator-=(difference_type k) noexcept
    {
      return *this += -k;
    }
    const_iterator& operator++() noexcept { return *this += 1; }
    const_iterator& operator--() noexcept { return *this += -1; }
    const_iterator operator++(int) noexcept
    {
      auto old = *this;
      ++*this;
      return old;
    }
    const_iterator operator--(int) noexcept
    {
      auto old = *this;
      --*this;
      return old;
    }
    friend const_iterator operator+(const_iterator i,
                                    difference_type k) noexcept
    {
      return i += k;
    }
    friend const_iterator operator+(difference_type k,
                                    const_iterator i) noexcept
    {
      return i += k;
    }
    friend const_iterator operator-(const_iterator i,
                                    difference_type k) noexcept
    {
      return i -= k;
    }
    friend difference_type operator-(const const_iterator& a,
                                     const const_iterator& b) noexcept
    {
      return a.m_row_ - b.m_row_;
    }
    friend bool operator==(const const_iterator& a,
                           const const_iterator& b) noexcept
    {
      return a.m_row_ == b.m_row_;
    }
    friend auto operator<=>(const const_iterator& a,
                            const const_iterator& b) noexcept
    {
      return a.m_row_ <=> b.m_row_;
    }

  private:
    const SampleMatrix* m_matrix_ {nullptr};
    difference_type m_row_ {0};
  };

  [[nodiscard]] const_iterator begin() const noexcept { return {*this, 0}; }
  [[nodiscard]] const_iterator end() const noexcept { return {*this, m_rows_}; }

  /// Same samples, compared as doubles (a NaN differs from itself).
  friend bool operator==(const SampleMatrix& a, const SampleMatrix& b)
  {
    return a.m_rows_ == b.m_rows_ && a.m_blocks_ == b.m_blocks_;
  }

private:
  std::vector<std::vector<double>> m_blocks_ {};
  std::size_t m_rows_ {0};
  std::size_t m_columns_ {0};
};

}  // namespace gtopt::stab
